#pragma once
/****************************************************************************
 * ganyu_control: compute body-rate setpoint from quad_state & LPSP
 ****************************************************************************/

#include <px4_platform_common/module.h>  // ModuleBase / PRINT_* 宏

class GanyuControl final : public ModuleBase<GanyuControl>
{
public:
	GanyuControl()  = default;
	~GanyuControl() override = default;

	// ModuleBase 必需接口
	static int           task_spawn(int argc, char *argv[]);
	static GanyuControl* instantiate(int argc, char *argv[]);
	static int           custom_command(int argc, char *argv[]);
	static int           print_usage(const char *reason = nullptr);
	int                  print_status() override;
	void                 run() override;
};

// PX4 入口（与 CMake MAIN 保持一致：ganyu_control_main）
extern "C" __EXPORT int ganyu_control_main(int argc, char *argv[]);
