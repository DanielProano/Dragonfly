#include "fpu.h"
#include "msg_tx.h"
#include "protocol.h"
#include "nvic.h"
#include "scheduler.h"
#include "comms_task.h"
#include "control_task.h"
#include "crsf.h"
#include "health_task.h"
#include "imu_task.h"
#include "comms.h"
#include "board.h"
#include "esc_test_task.h"
#include "sensor_print_task.h"
#include "motor_task.h"

int main(void) {
    nvic_init();
    fpu_init();
    board_init();

    control_init();
    //crsf_init();
    //health_init();
    imu_init();
    comms_init();
    //esc_test_init();
    //motor_init();

    task_create(imu_task, 4, "imu");
    //task_create(crsf_task, 3, "crsf");
    //task_create(esc_test_task, 3, "esc_test");
    //task_create(motor_task, 3, "motor");
    task_create(sensor_print_task, 1, "sensor_print");
    task_create(comms_task, 2, "comms");
    task_create(control_task, 3, "control");
    //task_create(health_task, 1, "health");

    scheduler_start();

    return 0;
}
