/** @file roundtrip.cpp
 * @brief 真正编译本地 restar 的 Gimbal 和 Solver，用两端独立的 CRC 和姿态变换互查。
 */
#include "io/gimbal/gimbal.hpp"
#include "tasks/auto_aim/solver.hpp"
#include <iostream>
#include <stdexcept>
#ifndef MI_MEMORY_SERIAL
#error "Offline test must never use a real serial port"
#endif
using namespace std::chrono_literals;
static_assert(sizeof(io::VisionToGimbal)==29 && sizeof(io::GimbalToVision)==43);

static void Check(bool ok, const char *what)
{
    if (!ok) throw std::runtime_error(what);
}

static io::GimbalStatus WaitMode(io::Gimbal &pc, io::GimbalMode mode)
{
    auto end=std::chrono::steady_clock::now()+2s;
    while (std::chrono::steady_clock::now()<end) {
        auto status=pc.status();
        if (status.mode==mode) return status;
        std::this_thread::sleep_for(2ms);
    }
    throw std::runtime_error("no matching CDC status");
}

int main(int argc, char **argv)
{
    Check(argc==2 || argc==3,"expected sentry.yaml path");
    bool passive=argc==3;
    serial::Serial::passive=passive;
    std::cout << "IN-MEMORY USB: serial device names are labels only; no hardware opened.\n" << std::flush;
    PeerBegin();
    auto_aim::Solver solver(argv[1]);
    io::Gimbal pc(argv[1],!passive,1000ms);
    auto idle=pc.status();
    Check(idle.mode==io::GimbalMode::IDLE && (serial::Serial::neutral>0)==!passive,"idle handshake");
    serial::Serial::enable=true;
    auto active=WaitMode(pc,io::GimbalMode::AUTO_AIM);
    Check(active.epoch>idle.epoch && !active.state.bullet_count,"stale status");
    // 夹具产生已知的向左偏航和抬头，验证的不仅是角度字段，还有上位机插值后的方向矩阵。
    Check(std::abs(active.state.yaw-0.2994)<0.0001 && std::abs(active.state.pitch+0.06596)<0.0001,
          "axis sign or units");
    auto q=pc.q_for(std::chrono::steady_clock::now(),100ms);
    Check(q.has_value(),"no interpolated orientation");
    solver.set_R_gimbal2world(*q);
    auto expected=(Eigen::AngleAxisd(active.state.yaw,Eigen::Vector3d::UnitZ()) *
                   Eigen::AngleAxisd(active.state.pitch,Eigen::Vector3d::UnitY())).toRotationMatrix();
    double error=(solver.R_gimbal2world()-expected).cwiseAbs().maxCoeff();
    Check(error<1e-5,"solver frame mismatch");
    pc.send(true,false,0.34f,0,0,-0.09f,0,0);
    Check(serial::Serial::commands==1 && serial::Serial::tracked,"SP mode 1 was not accepted");
    pc.send(false,false,0,0,0,0,0,0);
    Check(serial::Serial::neutral>=(passive?1u:2u) && !serial::Serial::tracked,"SP mode 0 failed to release");
    serial::Serial::enable=false;
    Check(WaitMode(pc,io::GimbalMode::IDLE).epoch>active.epoch,"idle epoch");
    std::cout<<"PASS restar Gimbal + Solver / native CDC: 29/43B, idle -> gimbal only -> idle, "
             <<"track -> neutral, yaw="<<active.state.yaw<<", pitch="<<active.state.pitch
             <<", matrix max error="<<error<<'\n';
}
