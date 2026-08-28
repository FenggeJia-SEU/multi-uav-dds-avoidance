#include "multi_uav/communication/MockCommunication.hpp"

#include <iostream>
#include <string>
#include <vector>

namespace
{
	namespace communication = multi_uav::communication;
	namespace core = multi_uav::core;

	int fail(const std::string& message)
	{
		std::cerr << "[FAIL] " << message << std::endl;
		return 1;
	}

	core::CollisionAlert makeAlert(
		core::UavId self_id,
		core::UavId peer_id,
		std::uint64_t sequence_number,
		bool active,
		core::CollisionRiskLevel risk_level)
	{
		core::CollisionAlert alert;
		alert.self_id = self_id;
		alert.peer_id = peer_id;
		alert.sequence_number = sequence_number;
		alert.alert_timestamp_ms = 10000 + sequence_number;
		alert.self_state_timestamp_ms = 9900 + sequence_number;
		alert.peer_state_timestamp_ms = 9950 + sequence_number;
		alert.active = active;
		alert.risk_level = risk_level;
		alert.tcpa_s = 5.0;
		alert.dcpa_3d_m = 3.0;
		alert.horizontal_separation_m = 2.5;
		alert.vertical_separation_m = 1.5;
		return alert;
	}

	const core::CollisionAlert* findAlert(
		const std::vector<core::CollisionAlert>& alerts,
		core::UavId peer_id)
	{
		for (const core::CollisionAlert& alert : alerts)
		{
			if (alert.peer_id == peer_id)
			{
				return &alert;
			}
		}

		return nullptr;
	}
}

int main()
{
	const core::UavId local_id = 101;
	communication::MockCommunication node;

	const core::CollisionAlert before_start = makeAlert(
		local_id,
		202,
		0,
		true,
		core::CollisionRiskLevel::WARNING);

	if (node.publishCollisionAlert(before_start))
	{
		return fail("publish succeeded before start");
	}

	if (!node.start(local_id))
	{
		return fail("failed to start Mock communication");
	}

	core::CollisionAlert invalid = before_start;
	invalid.self_id = 0;

	if (node.publishCollisionAlert(invalid))
	{
		return fail("accepted zero self_id");
	}

	invalid = before_start;
	invalid.peer_id = 0;

	if (node.publishCollisionAlert(invalid))
	{
		return fail("accepted zero peer_id");
	}

	invalid = before_start;
	invalid.self_id = invalid.peer_id;

	if (node.publishCollisionAlert(invalid))
	{
		return fail("accepted identical self_id and peer_id");
	}

	invalid = before_start;
	invalid.self_id = 999;

	if (node.publishCollisionAlert(invalid))
	{
		return fail("accepted alert from another local UAV");
	}

	invalid = before_start;
	invalid.active = true;
	invalid.risk_level = core::CollisionRiskLevel::NONE;

	if (node.publishCollisionAlert(invalid))
	{
		return fail("accepted active alert with NONE risk");
	}

	invalid = before_start;
	invalid.active = false;
	invalid.risk_level = core::CollisionRiskLevel::WARNING;

	if (node.publishCollisionAlert(invalid))
	{
		return fail("accepted inactive alert with non-NONE risk");
	}

	const core::CollisionAlert oldest = makeAlert(
		local_id,
		202,
		1,
		true,
		core::CollisionRiskLevel::WARNING);

	const core::CollisionAlert newest = makeAlert(
		local_id,
		202,
		3,
		true,
		core::CollisionRiskLevel::CRITICAL);

	const core::CollisionAlert delayed = makeAlert(
		local_id,
		202,
		2,
		true,
		core::CollisionRiskLevel::WARNING);

	const core::CollisionAlert another_peer = makeAlert(
		local_id,
		303,
		1,
		true,
		core::CollisionRiskLevel::WARNING);

	if (!node.publishCollisionAlert(oldest) ||
		!node.publishCollisionAlert(newest) ||
		!node.publishCollisionAlert(delayed) ||
		!node.publishCollisionAlert(another_peer))
	{
		return fail("failed to publish valid alerts");
	}

	std::vector<core::CollisionAlert> received =
		node.takeReceivedCollisionAlerts();

	if (received.size() != 2)
	{
		return fail("did not retain one latest alert per peer");
	}

	const core::CollisionAlert* peer_202 =
		findAlert(received, 202);

	const core::CollisionAlert* peer_303 =
		findAlert(received, 303);

	if (peer_202 == nullptr ||
		peer_202->sequence_number != 3 ||
		peer_202->risk_level !=
		core::CollisionRiskLevel::CRITICAL)
	{
		return fail("did not retain newest alert for peer 202");
	}

	if (peer_303 == nullptr ||
		peer_303->sequence_number != 1)
	{
		return fail("missing alert for peer 303");
	}

	if (!node.takeReceivedCollisionAlerts().empty())
	{
		return fail("take did not consume pending alerts");
	}

	if (!node.publishCollisionAlert(delayed))
	{
		return fail("transport rejected delayed valid alert");
	}

	if (!node.takeReceivedCollisionAlerts().empty())
	{
		return fail("delayed alert passed sequence high-water mark");
	}

	const core::CollisionAlert cleared = makeAlert(
		local_id,
		202,
		4,
		false,
		core::CollisionRiskLevel::NONE);

	if (!node.publishCollisionAlert(cleared))
	{
		return fail("failed to publish conflict-clear alert");
	}

	received = node.takeReceivedCollisionAlerts();
	peer_202 = findAlert(received, 202);

	if (peer_202 == nullptr ||
		peer_202->active ||
		peer_202->risk_level !=
		core::CollisionRiskLevel::NONE)
	{
		return fail("conflict-clear alert was not preserved");
	}

	node.stop();

	if (node.publishCollisionAlert(newest))
	{
		return fail("publish succeeded after stop");
	}

	if (!node.takeReceivedCollisionAlerts().empty())
	{
		return fail("stop did not clear alert cache");
	}

	if (!node.start(local_id))
	{
		return fail("failed to restart Mock communication");
	}

	const core::CollisionAlert restarted = makeAlert(
		local_id,
		202,
		0,
		true,
		core::CollisionRiskLevel::WARNING);

	if (!node.publishCollisionAlert(restarted))
	{
		return fail("failed to publish after restart");
	}

	received = node.takeReceivedCollisionAlerts();

	if (received.size() != 1 ||
		received[0].sequence_number != 0)
	{
		return fail("restart did not reset sequence baseline");
	}

	node.stop();

	std::cout
		<< "[PASS] Mock COLLISION_ALERT channel test"
		<< std::endl;

	return 0;
}