#ifndef KIN_CONFIG_H
#define KIN_CONFIG_H

/* 运动学 / 逆解算法层的关节数约定（纯算法层，不依赖 Arm 模块）。
 *
 * 约定：
 *   - 所有算法函数都以运行期参数 n 接收实际关节数，要求 KIN_MIN_JOINTS <= n <= KIN_MAX_JOINTS；
 *   - 静态工作缓冲区一律按 KIN_MAX_JOINTS 开，只使用前 n 项；
 *   - n = 6 时没有冗余自由度（零空间项恒为 0），n = 7 时保留零空间与权重逻辑。
 */
#define KIN_MAX_JOINTS   7U     /* 编译期上限：缓冲区大小 */
#define KIN_MIN_JOINTS   6U     /* 任务空间维度，少于它无法完成 6 维位姿任务 */
#define KIN_TASK_DIM     6U     /* 末端位姿误差维度：3 位置 + 3 姿态 */

#endif
