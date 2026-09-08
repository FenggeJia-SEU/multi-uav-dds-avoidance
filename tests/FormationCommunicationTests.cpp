#include "multi_uav/formation/FormationFollower.hpp"
#include "multi_uav/communication/CommunicationDiagnostics.hpp"
#ifdef FORMATION_USE_ZRDDS
#include "multi_uav/communication/ZrddsCommunication.hpp"
#include "FormationProcessCommunication.hpp"
#else
#include "multi_uav/communication/MockCommunication.hpp"
#endif
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <thread>

using namespace multi_uav;
namespace {
void stage(const char* message) {
    // Flush each marker so CTest retains the last completed phase after a native crash.
    std::cerr << "[FORMATION] " << message << std::endl;
}
void check(bool ok,const char* why) { if(!ok) throw std::runtime_error(why); }
void waitForDelivery() {
#ifdef FORMATION_USE_ZRDDS
    std::this_thread::sleep_for(std::chrono::milliseconds(40));
#endif
}
core::TimestampMs now() { return communication::diagnosticsWallClockMs(); }
bool receive(communication::ICommunication& sender,communication::ICommunication& receiver,
             core::FormationCommand& sent,core::FormationCommand& output) {
    for(int i=0;i<150;++i) {
        sent.timestamp_ms=now();sent.valid_until_ms=sent.timestamp_ms+4000;
        check(sender.publishFormationCommand(sent),"publish valid formation lease");waitForDelivery();
        if(receiver.takeLatestFormationCommand(61001,now(),output)) return true;
    }
    return false;
}
void none(communication::ICommunication& receiver,core::TimestampMs time,const char* why) {
    core::FormationCommand out;out.sequence_number=777;
    for(int i=0;i<5;++i) {
        waitForDelivery();check(!receiver.takeLatestFormationCommand(61001,time,out),why);
        check(out.sequence_number==777,"failed take changed output");
    }
}
}
int main(int argc, char** argv) {
    try {
#ifdef FORMATION_USE_ZRDDS
        if (formation_test::workerMode(argc, argv)) {
            communication::ZrddsCommunication endpoint(formation_test::workerDomain(argv));
            return formation_test::serveWorker(endpoint, argv);
        }
        // One Participant per process, as in deployment. Test-control pipes only
        // invoke APIs and collect assertions; inter-node traffic still uses DDS.
        formation_test::ProcessCommunication leader(argv[0],88),follower(argv[0],88),
            other(argv[0],88),isolated(argv[0],89);
#else
        (void)argc; (void)argv;
        communication::MockCommunication leader,follower,other;
#endif
        stage("start leader");
        check(leader.start(61001),"leader startup");
        stage("start follower");
        check(follower.start(61002),"follower startup");
        stage("start other receiver");
        check(other.start(61003),"other receiver startup");
#ifdef FORMATION_USE_ZRDDS
        stage("start isolated domain");
        check(isolated.start(61004),"isolated domain startup");
#endif
        core::FormationCommand c,out;c.target_uav_id=61002;c.leader_uav_id=61001;
        c.sequence_number=(std::uint64_t(1)<<40)+1;c.active=true;
        c.offset.east_m=-4.25;c.offset.north_m=3.125;c.offset.up_m=0.75;c.max_speed_mps=1.625;
        stage("first formation round trip");
        check(receive(leader,follower,c,out),"formation discovery/round trip timed out");
        check(out.target_uav_id==c.target_uav_id && out.leader_uav_id==c.leader_uav_id
            && out.sequence_number==c.sequence_number && out.active
            && out.valid_until_ms-out.timestamp_ms==4000 && out.offset.east_m==c.offset.east_m
            && out.offset.north_m==c.offset.north_m && out.offset.up_m==c.offset.up_m
            && out.max_speed_mps==c.max_speed_mps,"wire fields differ");
        stage("round trip verified; target and duplicate checks");
        none(follower,now(),"take should consume pending command");
        none(other,now(),"target filter failed");
        check(!other.publishFormationCommand(c),"non-leader published another leader's lease");
        check(leader.publishFormationCommand(c),"duplicate publication should be legal");
        none(follower,now(),"duplicate replay accepted");
        stage("future and expired command checks");
        auto invalid=c;invalid.sequence_number+=100;invalid.timestamp_ms=now()+100000;invalid.valid_until_ms=invalid.timestamp_ms+1000;
        check(leader.publishFormationCommand(invalid),"structurally valid future command write");
        none(follower,now(),"future command accepted");
        invalid=c;invalid.sequence_number+=101;invalid.timestamp_ms=now()-2000;invalid.valid_until_ms=invalid.timestamp_ms+1000;
        check(leader.publishFormationCommand(invalid),"expired command write");
        none(follower,now(),"expired command accepted");
        invalid=c;invalid.max_speed_mps=std::numeric_limits<double>::quiet_NaN();
        check(!leader.publishFormationCommand(invalid),"NaN accepted");
        invalid=c;invalid.target_uav_id=0;check(!leader.publishFormationCommand(invalid),"broadcast accepted");
        invalid=c;invalid.target_uav_id=61001;check(!leader.publishFormationCommand(invalid),"leader self-target accepted");
        stage("disable command");
        ++c.sequence_number;c.active=false;
        check(receive(leader,follower,c,out)&&!out.active,"disable lost or invalid future poisoned baseline");
        check(!follower.takeLatestFormationCommand(61003,now(),out),"leader binding changed without restart");
#ifdef FORMATION_USE_ZRDDS
        stage("diagnostics and domain isolation");
        const auto diag=follower.formationDiagnostics();
        check(diag.found,"sixth DDS topic missing");
        check(diag.samples_total>0&&diag.qos_configured,"formation diagnostic sample missing");
        check(diag.reliable&&diag.volatile_durability&&diag.history_depth==8
            &&diag.lifespan_ms==5000&&!diag.qos_events_supported,"formation QoS contract mismatch");
        none(isolated,now(),"formation crossed domain boundary");
        const auto isolated_diag=isolated.formationDiagnostics();
        check(isolated_diag.found&&isolated_diag.samples_total==0,
            "formation samples crossed domain boundary before target filtering");
#endif
        // Exercise actual command + UAV_STATE -> FormationFollower -> preferred velocity.
        stage("follower application tracking");
        formation::FormationControllerConfig cfg;cfg.leader_id=61001;cfg.follower_id=61002;
        formation::FormationFollower application(follower,cfg);
        ++c.sequence_number;c.active=true;c.max_speed_mps=2;c.offset=core::Position3D();c.offset.east_m=-4;
        bool tracking=false;
        const auto motion_start=now();
        for(int i=0;i<150&&!tracking;++i) {
            const auto t=now();c.timestamp_ms=t;c.valid_until_ms=t+4000;
            core::UavState l;l.uav_id=61001;l.timestamp_ms=t;l.position.east_m=10+(t-motion_start)/1000.0;l.position.up_m=5;l.velocity.east_mps=1;
            core::UavState self=l;self.uav_id=61002;self.position.east_m=l.position.east_m-4;
            check(leader.publishState(l)&&leader.publishFormationCommand(c),"closed loop DDS publication");waitForDelivery();
            const auto r=application.tick(self,now());tracking=r.tracking();
            if(tracking) check(std::abs(r.preferred_velocity.east_mps-1)<0.01,"DDS state did not drive follower");
        }
        check(tracking,"DDS follower application never tracked");
#ifdef FORMATION_USE_ZRDDS
        stage("tracking verified; expiration boundary");
        // The expiration boundary is exclusive even if DDS lifespan has not elapsed.
        ++c.sequence_number;c.timestamp_ms=now();c.valid_until_ms=c.timestamp_ms+1000;
        check(leader.publishFormationCommand(c),"boundary publication");
        none(follower,c.valid_until_ms,"expired boundary accepted");

        // All Formation-specific native behavior has now been checked. Ask every
        // one-Participant worker to leave at the process boundary before the
        // vendor SDK can concurrently tear down peers in this synthetic topology.
        stage("request process-boundary release for native workers");
        leader.requestProcessBoundaryExit();
        follower.requestProcessBoundaryExit();
        other.requestProcessBoundaryExit();
        isolated.requestProcessBoundaryExit();
        leader.finishProcessBoundaryExit();
        follower.finishProcessBoundaryExit();
        other.finishProcessBoundaryExit();
        isolated.finishProcessBoundaryExit();
        stage("all four native worker processes exited successfully");
#else
        stage("tracking verified; stop follower");
        follower.stop();
        stage("follower stopped; verify stopped take");
        check(!follower.takeLatestFormationCommand(61001,now(),out),"stopped take succeeded");
        stage("restart follower");
        check(follower.start(61002),"follower restart");c.sequence_number=1;
        stage("follower restarted; reset sequence round trip");
        check(receive(leader,follower,c,out)&&out.sequence_number==1,"restart did not reset sequence baseline");
        stage("restart round trip verified; expiration boundary");
        // The expiration boundary is exclusive even if DDS lifespan has not elapsed.
        ++c.sequence_number;c.timestamp_ms=now();c.valid_until_ms=c.timestamp_ms+1000;
        check(leader.publishFormationCommand(c),"boundary publication");none(follower,c.valid_until_ms,"expired boundary accepted");
        stage("stop leader");
        leader.stop();
        stage("leader stopped; verify stopped publish");
        check(!leader.publishFormationCommand(c),"stopped publish succeeded");
        stage("stopped publish verified");
        stage("stop other receiver");
        other.stop();
        stage("stop restarted follower");
        follower.stop();
        stage("all transport stops completed");
#endif
        std::cout<<"Formation communication and follower application contracts passed"
#ifdef FORMATION_USE_ZRDDS
                 <<" (native ZRDDS, domains 88/89)"
#else
                 <<" (Mock)"
#endif
                 <<'\n';
        stage("return; destructor idempotence check");
        return 0;
    }catch(const std::exception& e){std::cerr<<"[FAIL] "<<e.what()<<'\n';return 1;}
}
