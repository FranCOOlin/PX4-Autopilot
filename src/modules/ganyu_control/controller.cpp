/****************************************************************************
 * ganyu_control: subscribe LPSP & quad_state -> body rate sp (vehicle_rates_setpoint)
 * 数学实现对应用户给定的 Matlab 脚本（见注释中的等式标注）
 ****************************************************************************/

#include "controller.h"

#include <px4_platform_common/log.h>
#include <px4_platform_common/posix.h>
#include <px4_platform_common/time.h>

#include <uORB/uORB.h>
#include <uORB/Publication.hpp>
#include <uORB/topics/vehicle_local_position_setpoint.h>
#include <uORB/topics/vehicle_rates_setpoint.h>
#include <uORB/topics/quad_state.h>

#include <matrix/matrix/math.hpp>   // Vector3f, Dcmf, Quatf
#include <errno.h>
#include <cmath>                    // std::isfinite, sqrtf

using matrix::Vector3f;
using matrix::Dcmf;
using matrix::Quatf;
using namespace time_literals;

// ========== 常量：按 Matlab 脚本 ==========
static constexpr float beta = 0.5f;
static constexpr float kp   = 15.f;
static constexpr float kv   = 3.f;
static constexpr float kr   = 120.f;
static constexpr float hr   = 30.f;

static constexpr float mQ  = 1.0f;      // 机体质量（可后续做成 PX4 参数）
static constexpr float g   = 9.80665f;  // 重力加速度（NED: +Z 向下）
static const     Vector3f e3(0.f, 0.f, 1.f); // NED 的 e3

// 兼容各版本 PX4 matrix：点积
static inline float dot3(const Vector3f &u, const Vector3f &v)
{
	return u(0)*v(0) + u(1)*v(1) + u(2)*v(2);
}

// 将非有限分量置 0（状态“净化”）
static inline void sanitize_vec3(Vector3f &x)
{
	for (int i = 0; i < 3; i++) {
		if (!std::isfinite(x(i))) x(i) = 0.f;
	}
}

// 将四元数归一化；若长度异常→单位四元数
static inline Quatf sanitize_quat(float w, float x, float y, float z)
{
	const float n2 = w*w + x*x + y*y + z*z;
	if (!std::isfinite(n2) || n2 < 1e-12f) {
		return Quatf(1.f, 0.f, 0.f, 0.f);
	}
	const float invn = 1.f / sqrtf(n2);
	return Quatf(w*invn, x*invn, y*invn, z*invn);
}

// ---------- ModuleBase 框架 ----------
int GanyuControl::task_spawn(int, char *argv[])
{
	_task_id = px4_task_spawn_cmd("ganyu_control",
	                              SCHED_DEFAULT, SCHED_PRIORITY_DEFAULT, 1800,
	                              (px4_main_t)&run_trampoline, (char *const *)argv);
	if (_task_id < 0) { _task_id = -1; return -errno; }
	return PX4_OK;
}

GanyuControl* GanyuControl::instantiate(int, char *[])
{
	return new GanyuControl();
}

int GanyuControl::custom_command(int, char *[])
{
	return print_usage("unknown command");
}

int GanyuControl::print_usage(const char *reason)
{
	if (reason) { PX4_WARN("%s", reason); }

	PRINT_MODULE_DESCRIPTION(
		R"DESCR(
Compute vehicle_rates_setpoint from:
  - vehicle_local_position_setpoint (desired pos/vel/acc/yaw-rate),
  - quad_state (current pos/vel/att/ang-vel),
following the provided Matlab control script.
)DESCR");

	PRINT_MODULE_USAGE_NAME("ganyu_control", "modules");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
	return 0;
}

int GanyuControl::print_status()
{
	PX4_INFO("running");
	return 0;
}

// ---------- 主循环 ----------
void GanyuControl::run()
{
	// 订阅：期望 & 当前
	int sub_sp = orb_subscribe(ORB_ID(vehicle_local_position_setpoint));
	int sub_qs = orb_subscribe(ORB_ID(quad_state));

	px4_pollfd_struct_t fds[2];
	fds[0].fd = sub_sp; fds[0].events = POLLIN;
	fds[1].fd = sub_qs; fds[1].events = POLLIN;

	// 发布：角速度期望
	uORB::Publication<vehicle_rates_setpoint_s> pub_rates{ORB_ID(vehicle_rates_setpoint)};

	// 本地缓存（显式零初始化）
	vehicle_local_position_setpoint_s sp{};
	quad_state_s qs{};

	while (!should_exit()) {
		int pret = px4_poll(fds, 2, 1000);
		if (pret < 0) {
			PX4_ERR("poll error %d (errno %d)", pret, errno);
			px4_usleep(50_ms);
			continue;
		}

		bool any_updated = false;
		if (fds[0].revents & POLLIN) { orb_copy(ORB_ID(vehicle_local_position_setpoint), sub_sp, &sp); any_updated = true; }
		if (fds[1].revents & POLLIN) { orb_copy(ORB_ID(quad_state), sub_qs, &qs); any_updated = true; }

		if (!any_updated) { continue; }

		// ========== 读取&净化状态 ==========
		Vector3f p  { qs.px, qs.py, qs.pz };   sanitize_vec3(p);
		Vector3f v  { qs.vx, qs.vy, qs.vz };   sanitize_vec3(v);

		// 若姿态非法，则使用单位姿态（避免 Dcm 构造 NaN）
		Quatf q_att = sanitize_quat(qs.q[0], qs.q[1], qs.q[2], qs.q[3]);
		const Dcmf R(q_att);                  // body->world
		const Vector3f r3 = R * e3;           // 机体系 z 轴在世界系表达

		// ========== 读取&净化期望（LPSP） ==========
		Vector3f pd  { sp.x,  sp.y,  sp.z  }; sanitize_vec3(pd);
		Vector3f dpd { sp.vx, sp.vy, sp.vz }; sanitize_vec3(dpd);
		Vector3f d2pd = Vector3f{};           // 若有加速度字段可在此读入
		// Vector3f d2pd { sp.acceleration[0], sp.acceleration[1], sp.acceleration[2] }; // 你的分支若存在

		const float yaw_rate_sp = 0.f;        // 若有 sp.yawspeed 可用之

		// ========== Matlab 脚本对应实现 ==========
		// zp = p - pd;  zv = v - dpd;
		const Vector3f zp = p - pd;
		const Vector3f zv = v - dpd;

		// u = - kp*zp - kv*zv;
		const Vector3f u = (-kp) * zp + (-kv) * zv;

		// Fd = mQ*(u - g*e3 + d2pd);
		const Vector3f Fd = mQ * (u - g * e3 + d2pd);

		const float Td = Fd.norm();
		if (!std::isfinite(Td) || Td < 1e-6f) {
			PX4_ERR("bad Td (norm(Fd)): Td=%.4f, Fd=[%.3f %.3f %.3f]", (double)Td, (double)Fd(0), (double)Fd(1), (double)Fd(2));
			continue; // 避免除零或传播 NaN
		}

		// r3d = -Fd/Td;
		const Vector3f r3d = (-1.f / Td) * Fd;

		// r3 = R*e3;  T = Td * (r3d' * r3);  F = -T * r3;
		const float    T  = Td * dot3(r3d, r3);
		if (!std::isfinite(T)) {
    			PX4_ERR("bad T: %.6f", (double)T);
    			continue;
		}
		const Vector3f F  = -T * r3;

		// dzv = F/mQ + g*e3 - d2pd;
		const Vector3f dzv = (1.f / mQ) * F + g * e3 - d2pd;

		// dFd = mQ*(-kp*zv - kv*dzv + d3pd); 其中 d3pd=0
		const Vector3f dFd = mQ * ( (-kp) * zv + (-kv) * dzv );

		// dr3d = S(r3d)^2 * dFd / norm(Fd)
		const Vector3f dr3d = ( r3d * dot3(r3d, dFd) - dFd ) * (1.f / Td);

		// o = - S(e3)^2*( R'^*(r3d×dr3d) + (kr/hr)*(e3×(R'^*r3d)) + (Td/(mQ*hr))*(e3×(R'^*(beta*zp+zv))) ) - 1.5*yaw*e3
		const Dcmf     RT    = R.transpose();
		const Vector3f term1 = RT * (r3d % dr3d);
		const Vector3f term2 = (kr / hr) * ( e3 % (RT * r3d) );
		const Vector3f term3 = (Td / (mQ * hr)) * ( e3 % (RT * (beta * zp + zv)) );
		const Vector3f inside = term1 + term2 + term3;

		// -S(e3)^2 * inside == inside 的 XY 平面投影（去掉 z 分量）取相反数
		const Vector3f proj_xy = inside - e3 * dot3(e3, inside);

		Vector3f o = -proj_xy - 1.5f * yaw_rate_sp * e3;  // 最终三轴角速度（机体系）

		// ====== 最终发布前的 NaN/Inf 检查 ======
		if (!(std::isfinite(o(0)) && std::isfinite(o(1)) && std::isfinite(o(2)))) {
			PX4_ERR("NaN in rates: o=[%.3f %.3f %.3f], inputs: p=[%.2f %.2f %.2f], v=[%.2f %.2f %.2f], pd=[%.2f %.2f %.2f], dpd=[%.2f %.2f %.2f]",
			        (double)o(0), (double)o(1), (double)o(2),
			        (double)p(0), (double)p(1), (double)p(2),
			        (double)v(0), (double)v(1), (double)v(2),
			        (double)pd(0), (double)pd(1), (double)pd(2),
			        (double)dpd(0), (double)dpd(1), (double)dpd(2));
			continue;
		}

		// ========== 发布 vehicle_rates_setpoint ==========
		vehicle_rates_setpoint_s rates{};
		rates.timestamp = hrt_absolute_time();
		// rates.roll  = 0; //TODO
		// rates.pitch = 0;
		// rates.yaw   = 0;
		rates.roll  = o(0);
		rates.pitch = o(1);
		rates.yaw   = o(2);
		rates.thrust_body[0] = 0.0f;
		rates.thrust_body[1] = 0.0f;
		// rates.thrust_body[2] = -T/6.5;
		float thrust_ratio = T / 6.5f; // FRAN
		if (!std::isfinite(thrust_ratio)) {
		thrust_ratio = 0.0f;
		}
		if (thrust_ratio < 0.0f) {
		thrust_ratio = 0.0f;              // 防止 sqrt 负数
		}
		float tz = -sqrtf(thrust_ratio);

		// 可选：饱和到 PX4 常见的 [-1, 0] 范围，避免超界
		if (tz < -1.0f) tz = -1.0f;
		if (tz >  0.0f) tz =  0.0f;

		rates.thrust_body[2] = tz;
		pub_rates.publish(rates);
	}

	orb_unsubscribe(sub_sp);
	orb_unsubscribe(sub_qs);
}

// ---------- PX4 入口 ----------
extern "C" __EXPORT int ganyu_control_main(int argc, char *argv[])
{
	return GanyuControl::main(argc, argv);
}
