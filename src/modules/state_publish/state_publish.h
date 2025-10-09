#pragma once
/****************************************************************************
 *  uorb_triplet.h
 *
 *  最小 PX4 模块头文件：
 *  - 同时订阅 vehicle_angular_velocity / vehicle_attitude / vehicle_local_position
 *  - 任一话题有更新即打印三者“当前值”（未更新的保持上次值）
 *
 *  仅包含必需的声明；无参数/配置/自定义命令等冗余逻辑。
 ****************************************************************************/

#include <px4_platform_common/module.h>   // ModuleBase / PRINT_* 宏

/**
 * @brief 最小化模块类：继承 ModuleBase，提供任务创建、运行循环、状态输出。
 *
 * 设计原则：
 * - 只声明接口，具体实现放在 uorb_triplet.cpp
 * - 不持久化状态（缓存数据在 run() 的局部变量中维护）
 */
class statePublish final : public ModuleBase<statePublish>
{
public:
	// 使用默认构/析构；不需要拷贝/移动语义
	statePublish() = default;
	~statePublish() override = default;

	static statePublish *instantiate(int argc, char *argv[]);

	/**
	 * @brief 启动任务（线程）。由 ModuleBase::main() 调用。
	 * @return 0 表示成功，负值为 -errno
	 */
	static int task_spawn(int argc, char *argv[]);

	/**
	 * @brief 主循环：poll 三个订阅，任一更新即打印三者的当前值。
	 */
	void run() override;

	/**
	 * @brief status 命令的输出。
	 */
	int print_status() override;

	/**
	 * @brief 用法说明（start/stop/status）。
	 */
	static int print_usage(const char *reason = nullptr);

	static int custom_command(int argc, char *argv[]);

};

/**
 * @brief PX4 应用入口；转给 ModuleBase::main()。
 */
extern "C" __EXPORT int state_publish_main(int argc, char *argv[]);
