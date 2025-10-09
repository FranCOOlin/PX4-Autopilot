/****************************************************************************
 *  Minimal PX4 app: monitor three uORB topics and print on any update
 ****************************************************************************/

#include "state_publish.h"                // <— 关键：用头文件里的类声明
#include <px4_platform_common/log.h>      // PX4_INFO / PX4_ERR
#include <px4_platform_common/posix.h>    // px4_poll / px4_usleep
#include <px4_platform_common/time.h>
#include <uORB/uORB.h>
#include <errno.h>                        // errno

// 需要监听的三个主题
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_local_position.h>

#include <uORB/Publication.hpp>
#include <uORB/topics/quad_state.h>

using namespace time_literals;



#define LOG false   // 是否打印日志（true/false）

//================ ModuleBase 必需接口 ==================//

int statePublish::task_spawn(int argc, char *argv[])
{
	_task_id = px4_task_spawn_cmd("state_publish",
	                              SCHED_DEFAULT,
	                              SCHED_PRIORITY_DEFAULT,
	                              1400,                                  // 栈大小
	                              (px4_main_t)&run_trampoline,           // 入口跳板
	                              (char *const *)argv);

	if (_task_id < 0) {
		_task_id = -1;
		return -errno;
	}
	return PX4_OK;
}

statePublish *statePublish::instantiate(int argc, char *argv[])
{
    (void)argc;   // 抑制未使用参数告警
    (void)argv;   // 同上
    return new statePublish();
}
// 在 print_usage 附近加入这个实现（签名必须一字不差）
int statePublish::custom_command(int argc, char *argv[])
{
    (void)argc;
    (void)argv;
    // 没有额外子命令：统一回到用法说明
    return print_usage("unknown command");
}

int statePublish::print_status()
{
	PX4_INFO("running");
	return 0;
}

int statePublish::print_usage(const char *reason)
{
	if (reason) { PX4_WARN("%s", reason); }

	PRINT_MODULE_DESCRIPTION(
		R"DESCR(
Monitor three uORB topics (gyro, attitude, local position).
Whenever any of them updates, print the current values of all three
(others keep their last values).
)DESCR");

	PRINT_MODULE_USAGE_NAME("state_publish", "modules");
	PRINT_MODULE_USAGE_COMMAND("start");
	PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
	return 0;
}

//================ 主循环 ==================//

void statePublish::run()
{
	// 1) 订阅
	int sub_ang  = orb_subscribe(ORB_ID(vehicle_angular_velocity));
	int sub_att  = orb_subscribe(ORB_ID(vehicle_attitude));
	int sub_lpos = orb_subscribe(ORB_ID(vehicle_local_position));

	// 2) （可选）限频
	// orb_set_interval(sub_ang,  5);
	// orb_set_interval(sub_att,  5);
	// orb_set_interval(sub_lpos, 10);

	// 3) poll 句柄
	px4_pollfd_struct_t fds[3];
	fds[0].fd = sub_ang;  fds[0].events = POLLIN;
	fds[1].fd = sub_att;  fds[1].events = POLLIN;
	fds[2].fd = sub_lpos; fds[2].events = POLLIN;

	// 4) 数据缓存
	vehicle_angular_velocity_s ang{};
	vehicle_attitude_s         att{};
	vehicle_local_position_s   lpos{};

	// 5) 打印限速
	constexpr hrt_abstime kMinPrintInterval = 100_ms;
	hrt_abstime last_print = 0;
	bool header_printed = false;

	// 6) ★ 创建 quad_state 发布器（一次即可）
	uORB::Publication<quad_state_s> pub_quad{ORB_ID(quad_state)};

	while (!should_exit()) {
		int ret = px4_poll(fds, 3, 1000);

		if (ret < 0) {
			PX4_ERR("poll error %d (errno %d)", ret, errno);
			px4_usleep(50_ms);
			continue;
		}

		bool any_updated = false;

		if (fds[0].revents & POLLIN) {
			orb_copy(ORB_ID(vehicle_angular_velocity), sub_ang, &ang);
			any_updated = true;
		}
		if (fds[1].revents & POLLIN) {
			orb_copy(ORB_ID(vehicle_attitude), sub_att, &att);
			any_updated = true;
		}
		if (fds[2].revents & POLLIN) {
			orb_copy(ORB_ID(vehicle_local_position), sub_lpos, &lpos);
			any_updated = true;
		}

		// ★ 只要有任一更新：立即发布 quad_state（不做限频）
		if (any_updated) {
			quad_state_s qs{};
			qs.timestamp = hrt_absolute_time();

			// 按你的字段定义顺序：pos(px,py,pz) -> vel(vx,vy,vz) -> att(q[4]) -> ang-vel(gyro_rad[3])
			qs.px = lpos.x;
			qs.py = lpos.y;
			qs.pz = lpos.z;

			qs.vx = lpos.vx;
			qs.vy = lpos.vy;
			qs.vz = lpos.vz;

			qs.q[0] = att.q[0];
			qs.q[1] = att.q[1];
			qs.q[2] = att.q[2];
			qs.q[3] = att.q[3];

			qs.gyro_rad[0] = ang.xyz[0];
			qs.gyro_rad[1] = ang.xyz[1];
			qs.gyro_rad[2] = ang.xyz[2];

			pub_quad.publish(qs);
		}

		// 打印
		if (LOG&any_updated) {
			const hrt_abstime now = hrt_absolute_time();
			if (now - last_print >= kMinPrintInterval) {
				if (!header_printed) {
					PX4_INFO_RAW("\n"
					             "updated, data are:\n"
					             "  %-18s | %-28s | %-38s\n"
					             "  %-18s | %-28s | %-38s\n",
					             "gyro [rad/s]",
					             "attitude q [w x y z]",
					             "lpos [x y z m | vx vy vz m/s]",
					             "------------------",
					             "----------------------------",
					             "--------------------------------------");
					header_printed = true;
				}

				PX4_INFO_RAW("  [%7.3f %7.3f %7.3f] | [%6.3f %6.3f %6.3f %6.3f] | "
				             "[%6.2f %6.2f %6.2f | %6.2f %6.2f %6.2f]\n",
				             (double)ang.xyz[0], (double)ang.xyz[1], (double)ang.xyz[2],
				             (double)att.q[0],   (double)att.q[1],   (double)att.q[2],   (double)att.q[3],
				             (double)lpos.x,     (double)lpos.y,     (double)lpos.z,
				             (double)lpos.vx,    (double)lpos.vy,    (double)lpos.vz);

				last_print = now;
			}
		}
	}

	orb_unsubscribe(sub_ang);
	orb_unsubscribe(sub_att);
	orb_unsubscribe(sub_lpos);
}

//================ PX4 入口 ==================//

extern "C" __EXPORT int state_publish_main(int argc, char *argv[])
{
	return statePublish::main(argc, argv);
}
