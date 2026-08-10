#include <cassert>

#include "../CODE/experiment_spin_after_first_box_policy.h"

static void test_disabled_policy_never_runs()
{
    ExperimentSpinAfterFirstBoxPolicy policy = {0u};

    assert(!experiment_spin_after_first_box_policy_should_run(&policy, 0, 0));
    experiment_spin_after_first_box_policy_record_pending(&policy);
    assert(!experiment_spin_after_first_box_policy_should_run(&policy, 0, 0));
    assert(!experiment_spin_after_first_box_policy_should_run(&policy, 0, 1));
}

static void test_pending_is_one_shot_and_not_used_by_dry_run()
{
    ExperimentSpinAfterFirstBoxPolicy policy = {0u};

    assert(!experiment_spin_after_first_box_policy_should_run(&policy, 1, 0));
    experiment_spin_after_first_box_policy_record_pending(&policy);
    assert(!experiment_spin_after_first_box_policy_should_run(&policy, 1, 1));
    assert(experiment_spin_after_first_box_policy_should_run(&policy, 1, 0));

    experiment_spin_after_first_box_policy_clear_pending(&policy);
    assert(!experiment_spin_after_first_box_policy_should_run(&policy, 1, 0));
    experiment_spin_after_first_box_policy_record_pending(&policy);
    assert(!experiment_spin_after_first_box_policy_should_run(&policy, 0, 0));
}

static void test_clear_after_consume_allows_rearm()
{
    ExperimentSpinAfterFirstBoxPolicy policy = {0u};

    experiment_spin_after_first_box_policy_record_pending(&policy);
    assert(experiment_spin_after_first_box_policy_should_run(&policy, 1, 0));
    experiment_spin_after_first_box_policy_clear_pending(&policy);
    assert(!experiment_spin_after_first_box_policy_should_run(&policy, 1, 0));

    experiment_spin_after_first_box_policy_record_pending(&policy);
    assert(experiment_spin_after_first_box_policy_should_run(&policy, 1, 0));
}

int main()
{
    test_disabled_policy_never_runs();
    test_pending_is_one_shot_and_not_used_by_dry_run();
    test_clear_after_consume_allows_rearm();
    return 0;
}
