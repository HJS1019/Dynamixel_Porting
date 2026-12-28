// SPDX-License-Identifier: BSD-3-Clause
// Host-only clock, parameter store and in-memory topic transport. No devices,
// threads, ROS graph or vehicle commands leave this process.
#define PARAM_IMPLEMENTATION
#include <parameters/param.h>
#include <px4_platform_common/module_params.h>
#include "palletrone_flight_task_test_support.hpp"
#include <uORB/Subscription.hpp>
#include <px4_platform_common/px4_work_queue/WorkItem.hpp>
#include <uORB/topics/trajectory_setpoint.h>
#include <uORB/topics/vehicle_constraints.h>
#include <uORB/topics/landing_gear.h>
#include <uORB/topics/vehicle_trajectory_waypoint.h>
#include <uORB/topics/position_controller_status.h>
#include <uORB/topics/vehicle_command.h>
#include <map>
#include <vector>
#include <cstring>
#include <cassert>

namespace flight_task_test
{
hrt_abstime now = 10000000;
struct Topic {
	std::vector<unsigned char> data;
	unsigned generation{0};
};
static std::map<ORB_ID, Topic> topics;
static std::map<param_t, param_value_u> parameters;
void clear() { topics.clear(); parameters.clear(); now = 10000000; }
void publish(orb_id_t topic, const void *data)
{
	auto &slot = topics[static_cast<ORB_ID>(topic->o_id)];
	if (!data) { return; }
	slot.data.resize(topic->o_size);
	std::memcpy(slot.data.data(), data, topic->o_size);
	++slot.generation;
}
bool copy(orb_id_t topic, void *data)
{
	auto &slot = topics[static_cast<ORB_ID>(topic->o_id)];
	if (slot.data.empty()) { return false; }
	std::memcpy(data, slot.data.data(), slot.data.size());
	return true;
}
}

hrt_abstime hrt_absolute_time() { return flight_task_test::now; }
hrt_abstime hrt_elapsed_time(const volatile hrt_abstime *then) { return hrt_absolute_time() - *then; }

int param_get(param_t param, void *value)
{
	const auto found = flight_task_test::parameters.find(param);
	const auto &stored = found == flight_task_test::parameters.end() ? px4::parameters[param].val : found->second;
	std::memcpy(value, &stored, sizeof(stored));
	return 0;
}
int param_set(param_t param, const void *value)
{
	std::memcpy(&flight_task_test::parameters[param], value, sizeof(param_value_u));
	return 0;
}
int param_set_no_notification(param_t param, const void *value) { return param_set(param, value); }
void param_set_used(param_t) {}
param_type_t param_type(param_t param) { return px4::parameters_type[param]; }
const char *param_name(param_t param) { return px4::parameters[param].name; }

namespace uORB
{
bool Subscription::subscribe()
{
	if (_orb_id == ORB_ID::INVALID) { return false; }
	_node = &flight_task_test::topics[_orb_id];
	return true;
}
void Subscription::unsubscribe() { _node = nullptr; _last_generation = 0; }
bool Manager::orb_data_copy(void *handle, void *dst, unsigned &generation, bool only_if_updated)
{
	const auto &topic = *static_cast<flight_task_test::Topic *>(handle);
	if (topic.data.empty() || (only_if_updated && generation == topic.generation)) { return false; }
	std::memcpy(dst, topic.data.data(), topic.data.size());
	generation = topic.generation;
	return true;
}
unsigned Manager::updates_available(const void *handle, unsigned generation)
{
	return static_cast<const flight_task_test::Topic *>(handle)->generation - generation;
}
bool Manager::is_advertised(const void *handle)
{
	return !static_cast<const flight_task_test::Topic *>(handle)->data.empty();
}
void Manager::unregister_callback(void *, SubscriptionCallback *) {}
int Manager::orb_publish(const orb_metadata *meta, orb_advert_t, const void *data)
{
	flight_task_test::publish(meta, data);
	return 0;
}
int Manager::orb_unadvertise(orb_advert_t) { return 0; }
uint8_t Manager::orb_get_queue_size(const void *) { return 1; }
}

const orb_metadata *get_orb_meta(ORB_ID id)
{
	const orb_metadata *topics[] = {ORB_ID(trajectory_setpoint), ORB_ID(vehicle_constraints), ORB_ID(landing_gear),
		ORB_ID(vehicle_trajectory_waypoint_desired), ORB_ID(position_controller_status), ORB_ID(vehicle_command)};
	for (const auto *topic : topics) {
		if (static_cast<ORB_ID>(topic->o_id) == id) { return topic; }
	}
	assert(false && "unexpected publication in host harness");
	return nullptr;
}
pthread_mutex_t px4_modules_mutex = PTHREAD_MUTEX_INITIALIZER;

orb_advert_t orb_advertise(const orb_metadata *meta, const void *data)
{
	flight_task_test::publish(meta, data);
	return const_cast<orb_metadata *>(meta);
}
int orb_publish(const orb_metadata *meta, orb_advert_t, const void *data)
{
	flight_task_test::publish(meta, data);
	return 0;
}
int orb_unadvertise(orb_advert_t) { return 0; }

namespace px4
{
WorkItem::WorkItem(const char *name, const wq_config_t &) : _item_name(name) {}
WorkItem::~WorkItem() = default;
void WorkItem::print_run_status() {}
void WorkQueue::Add(WorkItem *) { assert(false && "host tests must drive the loop explicitly"); }
}

perf_counter_t perf_alloc(perf_counter_type, const char *) { return nullptr; }
void perf_free(perf_counter_t) {}
void perf_begin(perf_counter_t) {}
void perf_end(perf_counter_t) {}
void perf_print_counter(perf_counter_t) {}
