#include <stdio.h>
#include <stdlib.h>

#include "project_compile_switches.h"

int main(void)
{
    if (!PWA_ENABLED ||
        !PWA_MONITOR_ONLY_ENABLED ||
        !DRIVER_CURRENT_ADC_ENABLED) {
        printf("pwa_monitor_config_test: monitor-only ADC/speed flags are inactive\n");
        return EXIT_FAILURE;
    }

    printf("pwa_monitor_config_test: PASS\n");
    return EXIT_SUCCESS;
}
