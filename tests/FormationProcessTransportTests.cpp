#include "FormationProcessCommunication.hpp"
#include "multi_uav/communication/MockCommunication.hpp"
#include <cmath>
#include <limits>

int main(int argc, char** argv) {
    using namespace formation_test;
    try {
        if (workerMode(argc, argv)) {
            int result = 0;
            {
                comm::MockCommunication endpoint;
                result = serveWorker(endpoint, argv);
            }
            // Explicit failure fixture: Exit acknowledgement alone cannot mean PASS.
            return workerDomain(argv) == 89 ? 17 : result;
        }
        ProcessCommunication endpoint(argv[0], 88);
        require(!endpoint.start(0), "invalid startup was hidden by the proxy");
        require(endpoint.start(61001), "worker startup failed");
        core::FormationCommand command;
        command.target_uav_id = 61002; command.leader_uav_id = 61001;
        command.sequence_number = (std::uint64_t(1) << 40) + 3;
        command.timestamp_ms = comm::diagnosticsWallClockMs();
        command.valid_until_ms = command.timestamp_ms + 1000;
        command.active = true;
        command.offset.east_m = -4.25; command.offset.north_m = 3.125;
        command.offset.up_m = 0.75; command.max_speed_mps = 1.625;
        require(endpoint.publishFormationCommand(command), "remote valid publish failed");
        auto output = command;
        require(!endpoint.takeLatestFormationCommand(61002, command.timestamp_ms, output),
                "single Mock endpoint unexpectedly received a peer command");
        require(output.sequence_number == command.sequence_number &&
                output.timestamp_ms == command.timestamp_ms && output.valid_until_ms == command.valid_until_ms &&
                output.target_uav_id == command.target_uav_id && output.leader_uav_id == command.leader_uav_id &&
                output.active == command.active && output.offset.east_m == -4.25 &&
                output.offset.north_m == 3.125 && output.offset.up_m == 0.75 && output.max_speed_mps == 1.625,
                "failed take did not preserve the caller's complete output over IPC");
        auto invalid = command; invalid.max_speed_mps = std::numeric_limits<double>::quiet_NaN();
        require(!endpoint.publishFormationCommand(invalid), "NaN was lost during IPC");
        core::UavState state;
        state.uav_id = 61001; state.timestamp_ms = command.timestamp_ms;
        require(endpoint.publishState(state), "remote state publish failed");
        require(endpoint.takeReceivedStates().empty(), "self-state filter changed");
        endpoint.stop(); endpoint.stop();
        require(!endpoint.publishFormationCommand(command), "stopped worker accepted publish");
        require(endpoint.start(61001), "same worker restart failed");
        require(endpoint.publishFormationCommand(command), "restarted worker publish failed");
        endpoint.stop(); endpoint.finish();

        ProcessCommunication failing_exit(argv[0], 89);
        require(failing_exit.start(61002), "exit fixture startup failed");
        failing_exit.stop();
        bool exit_failure_reported = false;
        try { failing_exit.finish(); }
        catch (const std::runtime_error& e) {
            exit_failure_reported = std::string(e.what()).find("shutdown/destruction") != std::string::npos;
        }
        require(exit_failure_reported, "nonzero child exit was reported as success");

        ProcessCommunication process_boundary_exit(argv[0], 90);
        require(process_boundary_exit.start(61004), "process-boundary exit fixture startup failed");
        process_boundary_exit.requestProcessBoundaryExit();
        process_boundary_exit.finishProcessBoundaryExit();

        ProcessCommunication failing_request(argv[0], 88);
        require(failing_request.start(61003), "request fixture startup failed");
        bool request_failure_reported = false;
        // Mock has no native diagnostic source: the worker throws and exits with 1.
        try { failing_request.formationDiagnostics(); }
        catch (const std::runtime_error&) { request_failure_reported = true; }
        require(request_failure_reported, "child failure while answering RPC was ignored");
        std::cout << "Formation process control: lifecycle, scalar fidelity, normal/process-boundary exit, child failure checks passed"
                  << std::endl;
        return 0;
    } catch (const std::exception& e) {
        std::cerr << "[FORMATION-WORKER/TEST] " << e.what() << std::endl;
        return 1;
    }
}
