"""Build the S100 transport and policy from pinned, separate source copies."""
from pathlib import Path
import hashlib
root=Path(__file__).resolve().parents[1]
src=root/'upstream/rl_sar'
build=root/'adapter-build'
build.mkdir(exist_ok=True)
assert hashlib.sha256((src/'policy/d1/robot_lab/policy_onnx.onnx').read_bytes()).hexdigest()=='c81ec758952045175340450a8e77a9aacaf9da1bd338bf90613d0e7a96bab2e6'
cpp=(src/'src/rl_sar/src/rl_real_d1.cpp').read_text()
def method(sig):
    start=cpp.index(sig)
    end=cpp.index('\n}',start)+2
    return cpp[start:end].replace('RL_Real::','D1::')+'\n'
# Use the upstream inference and command shaping verbatim. The S100 supplies its own
# input; no Jetson CAN objects, keyboard thread, USB-LoRa or global cmd_vel.
f=method('std::vector<float> RL_Real::Forward()')
f+=method('void RL_Real::ResetCommandSmoothing()')
f+=method('std::vector<float> RL_Real::SmoothCommands(')
h=(src/'src/rl_sar/include/rl_real_d1.hpp').read_text()
(build/'buttons.inc').write_text(h[h.index('class Button'):h.index('class RL_Real')])
f+=method('void RL_Real::GetSysJoystick()')
run=method('void RL_Real::RunModel()')
# No shared ROS navigation command subscription in the independent gamepad port.
a=run.index('#if !defined(USE_CMAKE)')
run=run[:a]+run[run.index('#endif',a)+6:]
(build/'inference.inc').write_text(f+run)

# Keep D1 as the unique source of axis directions, MIT ranges and bit packing.
import re
groups=[re.search(r'directionMotor_'+k+r'\s*\{([^}]+)\}',h).group(1) for k in ('Front','Back')]
signs=[int(n) for g in groups for n in g.split(',')]
assert len(signs)==12 and all(abs(n)==1 for n in signs)
motor=(src/'src/dmbot_serial/src/protocol/damiao.cpp').read_text()
ranges=re.search(r'\{([\d., ]+)\},\s*// DM6248P',motor).group(1).split(',')
codec=motor[motor.index('void Motor_Control::control_mit('):]
pack=codec[codec.index('static auto float_to_uint'):codec.index('uint16_t id = DM_Motor.GetCanId()')]
pack+=codec[codec.index('uint16_t kp_uint'):codec.index('if(current_can_mode_')]
pack=pack.replace('Limit_param limit_param_cmd = m->get_limit_param();','')
for n,v in zip(('Q','DQ','TAU'),('pmax','vmax','tmax')):
    pack=pack.replace('limit_param_cmd.'+n+'_MAX',v)
fd=codec[codec.index('canfd_frame frame{}'):]
pack+=fd[fd.index('frame.data[0]'):fd.index('socket_can_.write')].replace('frame.data[','data[')
assert 'socket' not in pack and pack.count('data[')==8
(build/'mapping.hpp').write_text("""#pragma once
#include <array>
#include <cstdint>
#include <stdexcept>
#include <cmath>
namespace d1 {
inline constexpr int direction[]={%s};
inline constexpr float pmax=%s,vmax=%s,tmax=%s;
inline std::array<uint8_t,8> encode(int i,float kp,float kd,float q,float dq,float tau){
    if(kp<0||kp>500||kd<0||kd>5||std::abs(q)>pmax||std::abs(dq)>vmax||std::abs(tau)>tmax)
        throw std::runtime_error("MIT output outside codec range");
    q*=direction[i];dq*=direction[i];tau*=direction[i];
    std::array<uint8_t,8> data{};
    %s
    return data;
}
}
"""%(','.join(map(str,signs)),*ranges,pack))

# Preload only the pinned D1 ONNX session. Keep InitRL's state, history, command
# and observation initialization on each FSM entry. Do not edit the vendor tree.
sdk=(src/'src/rl_sar/library/core/rl_sdk/rl_sdk.cpp').read_text()
statement='this->model = InferenceRuntime::ModelFactory::load_model(model_path);'
assert sdk.count(statement)==1
(build/'s100_sdk.cpp').write_text(sdk.replace(statement,
    'if (!this->model || robot_config_path != "d1/robot_lab") { '+statement+' }'))
