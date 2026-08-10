#ifndef EXPERIMENT_SPIN_AFTER_FIRST_BOX_POLICY_H
#define EXPERIMENT_SPIN_AFTER_FIRST_BOX_POLICY_H

/* 发车后第一个箱子原地旋转 N 圈实验的挂起策略。
 *
 * 语义与 START_ZONE_INTEGER_GRID_ALIGN 相同：发车交接接受有效地图后
 * record_pending 挂起一次；首次非 dry-run 观察转向消费并 clear_pending；
 * 下一轮交接的合同清理同时清掉旧 pending。开关关闭时全部函数退化为 no-op，
 * 不引入任何运行时状态。
 */

typedef struct {
    unsigned int pending;
} ExperimentSpinAfterFirstBoxPolicy;

static inline int experiment_spin_after_first_box_policy_should_run(
    const ExperimentSpinAfterFirstBoxPolicy *policy,
    int enabled,
    int dry_run)
{
    return enabled && !dry_run && policy && policy->pending != 0u;
}

static inline void experiment_spin_after_first_box_policy_record_pending(
    ExperimentSpinAfterFirstBoxPolicy *policy)
{
    if (policy) {
        policy->pending = 1u;
    }
}

static inline void experiment_spin_after_first_box_policy_clear_pending(
    ExperimentSpinAfterFirstBoxPolicy *policy)
{
    if (policy) {
        policy->pending = 0u;
    }
}

#endif
