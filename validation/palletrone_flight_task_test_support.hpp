// SPDX-License-Identifier: BSD-3-Clause
#pragma once
#include <drivers/drv_hrt.h>
#include <uORB/uORB.h>

namespace flight_task_test
{
extern hrt_abstime now;
void clear();
void publish(orb_id_t topic, const void *data);
bool copy(orb_id_t topic, void *data);
}
