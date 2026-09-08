#include "multi_uav/communication/MockCommunication.hpp"
#include "multi_uav/simulation/AlgorithmSimulation.hpp"
#include "multi_uav/simulation/FormationGuidance.hpp"
#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>

namespace {
namespace sim = multi_uav::simulation;
namespace comm = multi_uav::communication;
namespace core = multi_uav::core;
void check(bool value, const char* message) { if (!value) throw std::runtime_error(message); }
double distance(const core::Position3D& a, const core::Position3D& b) {
    return std::hypot(a.east_m-b.east_m,a.north_m-b.north_m);
}
struct Run {
    comm::MockCommunication control;
    std::unique_ptr<sim::AlgorithmSimulationController> controller;
    std::vector<std::unique_ptr<comm::MockCommunication>> communications;
    std::vector<std::unique_ptr<sim::AlgorithmSimulationVehicle>> nodes;
    Run(const std::string& scenario, const std::string& planner) {
        sim::AlgorithmSimulationConfig config; config.scenario=scenario; config.planner=planner;
        check(control.start(sim::algorithmControllerId), "controller startup");
        controller.reset(new sim::AlgorithmSimulationController(control,config));
        for (const auto& vehicle : sim::makeAlgorithmScenario(config,100000)) {
            communications.emplace_back(new comm::MockCommunication());
            check(communications.back()->start(vehicle.initial_state.uav_id), "member startup");
            nodes.emplace_back(new sim::AlgorithmSimulationVehicle(*communications.back(),config,vehicle.initial_state.uav_id,100000));
        }
    }
    void tick(core::TimestampMs now, bool complete=true) {
        for (std::size_t i=0; i<nodes.size(); ++i) if (complete || i != 1) check(nodes[i]->tick(now),"member tick");
        check(controller->step(now),"controller tick");
    }
};
}
int main() {
    try {
        for (const std::string scenario : {"formation-switch","formation-recovery"}) {
            sim::AlgorithmSimulationConfig a,b; a.scenario=b.scenario=scenario; a.planner="none"; b.planner="orca";
            const auto av=sim::makeAlgorithmScenario(a,1000),bv=sim::makeAlgorithmScenario(b,1000);
            check(av.size()==bv.size() && av.size()==(scenario=="formation-switch"?3u:4u),"fleet size");
            for (std::size_t i=0;i<av.size();++i) {
                check(distance(av[i].initial_state.position,bv[i].initial_state.position)==0 &&
                    distance(av[i].goal,bv[i].goal)==0 && av[i].cruise_speed_mps==bv[i].cruise_speed_mps,"unfair formation comparison");
            }
            auto previous=sim::formationReference(scenario,0);
            for (core::TimestampMs t=10;t<=40000;t+=10) {
                const auto next=sim::formationReference(scenario,t);
                for (std::size_t i=0;i<3;++i) {
                    check(distance(next.slots[i],previous.slots[i])<0.05,"formation slot teleported");
                    for(std::size_t j=i+1;j<3;++j) check(distance(next.slots[i],next.slots[j])>3.0,"nominal slots violate spacing");
                }
                previous=next;
            }
            for (const std::string planner : {"none","orca"}) {
                Run r(scenario,planner); bool line=false,column=false,avoiding=false,recovering=false;
                bool fused_avoiding=false,fused_recovering=false,measured_leader=false;
                core::TimestampMs now=100000;
                for(;now<=162000;now+=100) {
                    r.tick(now);
                    const auto json=r.controller->metadataJson(now);
                    line=line || json.find("\"shape\":\"LINE\"")!=std::string::npos;
                    column=column || json.find("\"shape\":\"COLUMN\"")!=std::string::npos;
                    avoiding=avoiding || json.find("\"tracking_state\":\"AVOIDING\"")!=std::string::npos;
                    recovering=recovering || json.find("\"tracking_state\":\"RECOVERING\"")!=std::string::npos;
                    fused_avoiding=fused_avoiding || json.find("\"fusion_state\":\"AVOIDING\"")!=std::string::npos;
                    fused_recovering=fused_recovering || json.find("\"fusion_state\":\"RECOVERING\"")!=std::string::npos;
                    measured_leader=measured_leader || (json.find("\"version\":2")!=std::string::npos
                        && json.find("\"control_source\":\"MEASURED_LEADER\"")!=std::string::npos
                        && json.find("\"role\":\"LEADER\"")!=std::string::npos
                        && json.find("\"role\":\"FOLLOWER\"")!=std::string::npos);
                    if (r.controller->phase()=="COMPLETED" || r.controller->phase()=="TIMED_OUT") break;
                }
                const auto m=r.controller->metrics();
                check(r.controller->phase()=="COMPLETED" && m.reached_uavs==av.size(),"formation did not finish");
                check(m.commands_published>0 && m.incomplete_state_ticks==0,"formation command/data path");
                check(measured_leader,"measured-leader fusion metadata missing");
                if (scenario=="formation-switch") check(line && column && m.collision_pairs==0,"switch stages or spacing");
                else if(planner=="none") check(m.collision_pairs>0 && m.minimum_separation_m<1,"no-avoidance contrast missing");
                else {
                    check(m.collision_pairs==0 && avoiding && recovering
                        && fused_avoiding && fused_recovering,
                        "formation/avoidance fusion stages missing");
                    check(r.controller->metadataJson(now).find("\"recovery_count\":1")!=std::string::npos,"recovery not confirmed");
                }
                const auto final=sim::formationReference(scenario,35000);
                for(std::size_t i=0;i<3;++i) check(distance(r.nodes[i]->currentObservation().position,final.slots[i])<=0.25,"member did not return to slot");
                for(int i=1;i<=5;++i) r.tick(now+i*100);
                check(r.controller->metrics().commands_published==m.commands_published,"terminal formation restarted");
                std::cout<<scenario<<' '<<planner<<" min="<<m.minimum_separation_m<<" collisions="<<m.collision_pairs<<'\n';
            }
        }
        {
            Run r("formation-recovery","orca");
            for(core::TimestampMs now=100000;now<=102300;now+=100) r.tick(now,now<=102000);
            const auto commands=r.controller->metrics().commands_published;
            const auto before=r.controller->metadataJson(102300);
            const auto key=before.find("\"script_time_ms\":");
            const auto clock=before.substr(key,before.find(',',key)-key);
            for(core::TimestampMs now=102400;now<=103000;now+=100) r.tick(now,false);
            const auto held=r.controller->metadataJson(103000);
            check(held.find(clock)!=std::string::npos && held.find("\"rms_error_m\":null")!=std::string::npos,"missing state advanced script or fabricated error");
            check(r.controller->metrics().commands_published==commands,"missing member refreshed commands");
            check(std::abs(r.nodes[0]->currentObservation().velocity.east_mps)<1e-9,"watchdog failed");
            r.tick(103100);
            check(r.controller->metrics().commands_published>commands,"formation failed to resume");
        }
        {
            sim::FormationObserver observer; const auto ref=sim::formationReference("formation-recovery",0);
            std::vector<core::UavState> states(3);
            for(std::size_t i=0;i<3;++i) { states[i].uav_id=static_cast<core::UavId>(64001+i); states[i].position=ref.slots[i]; }
            observer.observe(ref,states,true,true,1000);
            observer.observe(ref,states,true,false,1100);
            observer.observe(ref,states,true,false,3000);
            check(observer.recoveryCount()==0,"recovered before dwell");
            observer.observe(ref,states,false,false,3100);
            check(!observer.available(),"missing data considered stable");
            observer.observe(ref,states,true,false,3200);
            observer.observe(ref,states,true,false,5100);
            check(observer.recoveryCount()==0,"missing data did not reset dwell");
            observer.observe(ref,states,true,false,5200);
            check(observer.recoveryCount()==1,"stable recovery not counted");
            observer.observe(ref,states,true,false,9000);
            check(observer.recoveryCount()==1,"recovery repeatedly counted");
        }
        std::cout<<"Formation simulation contracts passed.\n";
        return 0;
    } catch(const std::exception& e) { std::cerr<<"[FAIL] "<<e.what()<<'\n'; return 1; }
}
