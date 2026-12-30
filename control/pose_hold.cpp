// OpenArm pose hold.
// After enable, slews to the fixed hold pose, settles, then locks the
// gripper with MIT task-space position control. q_des only corrects the
// 6D gripper error, so the elbow swivel stays free. kp stays on; kp=0
// impedance holds at rest but rings after a small push.
// Ctrl-C returns to zero, then disables.

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <controller/dynamics.hpp>
#include <csignal>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <openarm/can/socket/openarm.hpp>
#include <openarm/damiao_motor/dm_motor_constants.hpp>
#include <openarm_constants.hpp>
#include <openarm_port/openarm_init.hpp>
#include <sstream>
#include <thread>
#include <vector>

std::atomic<bool> keep_running(true);
std::atomic<bool> abort_home(false);

namespace {
constexpr size_t kArmJointCount = 7;
constexpr double kGravityScale[kArmJointCount] = {1.1, 1.1, 1.0, 1.0, 1.0, 1.6, 1.6};
constexpr double kEffortLimit[kArmJointCount] = {40.0, 40.0, 27.0, 27.0, 7.0, 7.0, 7.0};
constexpr double kMoveKp[kArmJointCount] = {70.0, 70.0, 70.0, 60.0, 10.0, 10.0, 10.0};
constexpr double kMoveKd[kArmJointCount] = {2.75, 2.5, 2.0, 2.0, 0.7, 0.6, 0.5};
constexpr double kLockKp[kArmJointCount] = {55.0, 55.0, 48.0, 42.0, 12.0, 12.0, 12.0};
constexpr double kLockKd[kArmJointCount] = {1.05, 1.00, 0.85, 0.75, 0.32, 0.28, 0.26};
constexpr double kHoldKp[kArmJointCount] = {22.0, 22.0, 20.0, 16.0, 8.0, 8.0, 8.0};
constexpr double kHoldKd[kArmJointCount] = {0.70, 0.65, 0.55, 0.50, 0.22, 0.20, 0.18};
constexpr double kDocJointPreference[kArmJointCount] = {0.45, 0.22, 0.18, 0.55, 0.35, 3.2, 3.2};
constexpr double kDocKp[kArmJointCount] = {65.0, 55.0, 48.0, 60.0, 24.0, 80.0, 80.0};
constexpr double kDocKd[kArmJointCount] = {1.80, 1.65, 1.40, 1.25, 1.10, 1.70, 1.30};
constexpr double kDocCartKpPos = 2600.0;
constexpr double kDocCartKpRot = 50.0;
constexpr double kDocLevelPitchUpRad = 5.5 * 3.141592653589793 / 180.0;
constexpr double kDocCartZeta = 0.06;
constexpr double kDocCartForcePos = 32.0;
constexpr double kDocCartForceRot = 2.8;
constexpr double kDocCartTauLimit[kArmJointCount] = {6.0, 6.0, 4.0, 4.0, 3.0, 3.0, 3.0};
constexpr double kDocCartPosDeadzone = 0.0005;
constexpr double kDocCartRotDeadzone = 0.005;
constexpr double kDocCorrGain = 2.0;
constexpr double kDocCartLinDeadzone = 0.012;
constexpr double kDocCartAngDeadzone = 0.050;
constexpr double kDocCartRampS = 0.60;
constexpr double kDocCartTauRate = 80.0;
constexpr double kDocTaskDamp = 0.16;
constexpr double kDocTaskDampLin = 0.030;
constexpr double kDocTaskDampAng = 0.30;
constexpr double kDocCartTwistAlpha = 0.10;
constexpr double kDocDnsLow = 0.76;
constexpr double kDocDnsMid = 0.38;
constexpr double kDocDnsHigh = 1.26;
constexpr double kDocDnsHighSpeed = 1.60;
constexpr double kDocFrictionScale = 1.40;
constexpr double kDocCoriolisScale = 0.0;
constexpr double kDocCoriolisLimit = 1.5;
constexpr double kDocCartKiPos = 0.0;
constexpr double kDocCartKiRot = 0.0;
constexpr double kDocCartIntForcePos = 4.0;
constexpr double kDocCartIntForceRot = 0.35;
constexpr double kDocCartIntRestQd = 0.08;
constexpr double kDocCartIntRestW = 0.10;
constexpr double kDocCartIntLeak = 0.992;
constexpr double kDocVelAlpha = 0.28;
constexpr double kFricFc[kArmJointCount] = {0.306, 0.306, 0.40, 0.166, 0.050, 0.093, 0.172};
constexpr double kFricK[kArmJointCount] = {28.417,  28.417,  29.065, 130.038,
                                           151.771, 242.287, 7.888};
constexpr double kFricFv[kArmJointCount] = {0.063, 0.063, 0.604, 0.813, 0.029, 0.072, 0.084};
constexpr double kFricFo[kArmJointCount] = {0.088, 0.088, 0.008, -0.058, 0.005, 0.009, -0.059};
constexpr double kDocMaxCorrection = 0.10;
constexpr double kDocQdDesLimit = 2.2;
constexpr double kShakeReleaseQd = 0.40;
constexpr int kShakeReleaseCycles = 120;
constexpr double kDocRunawayQd = 3.2;
constexpr double kDocRunawayAng = 2.2;
constexpr double kDocRunawayWristQd = 2.2;
constexpr int kDocRunawayCycles = 20;
constexpr double kDocWatchdogS = 0.5;
constexpr double kJacDamping = 0.02;
constexpr double kDocJacDamping = 0.010;
constexpr double kMaxCorrection = 0.10;
constexpr double kPosDeadzone = 0.003;
constexpr double kRotDeadzone = 0.030;
constexpr double kCorrectionGain = 0.50;
constexpr double kDocPosDeadzone = 0.001;
constexpr double kDocRotDeadzone = 0.001;
constexpr double kDocPosWeight = 1.0;
constexpr double kDocRotWeight = 12.0;
constexpr double kShakeQd = 2.5;
constexpr double kSettleS = 0.40;
constexpr double kSlewRadS = 0.25;
constexpr double kArriveQ = 0.035;
constexpr double kArriveQd = 0.08;
constexpr double kMoveTimeoutS = 30.0;
constexpr const char* kLogDir = "/home/cereboto/worktest/openarm_pose_hold/logs";

// Nullspace-budget hold: J3 centered, elbow bent, gripper horizontal.
constexpr double kHoldV2Right[kArmJointCount] = {0.523599, 0.523599, 0.000000, 1.151917,
                                                 0.453466, 0.152308, 0.207230};
constexpr double kHoldV2Left[kArmJointCount] = {-0.523599, -0.523599, 0.000000, 1.151917,
                                                -0.453466, -0.152308, -0.207230};
constexpr double kHoldV1Right[kArmJointCount] = {-0.1057, 0.2371, 0.1387, 1.8163,
                                                 0.2643,  0.0734, -0.1661};
constexpr double kHoldV1Left[kArmJointCount] = {0.1057,  -0.2371, -0.1387, 1.8163,
                                                -0.2643, -0.0734, 0.1661};

std::string log_stamp() {
    const auto now = std::chrono::system_clock::now();
    const std::time_t raw = std::chrono::system_clock::to_time_t(now);
    std::tm local{};
    localtime_r(&raw, &local);
    std::ostringstream out;
    out << std::put_time(&local, "%Y%m%d_%H%M%S");
    return out.str();
}

void write_csv_values(std::ofstream& out, const std::vector<double>& values) {
    for (double value : values) {
        out << ',' << value;
    }
}

void write_csv_header(std::ofstream& out) {
    out << "t,hold,watchdog,runaway_count,dp_mm,dR,v,w,max_qd,dns,task_damp";
    for (int i = 1; i <= 7; ++i) {
        out << ",q" << i;
    }
    for (int i = 1; i <= 7; ++i) {
        out << ",qd" << i;
    }
    for (int i = 1; i <= 7; ++i) {
        out << ",qd_filt" << i;
    }
    out << ",px,py,pz,rx,ry,rz";
    for (int i = 1; i <= 7; ++i) {
        out << ",q_des" << i;
    }
    for (int i = 1; i <= 7; ++i) {
        out << ",qd_des" << i;
    }
    for (int i = 1; i <= 7; ++i) {
        out << ",kp" << i;
    }
    for (int i = 1; i <= 7; ++i) {
        out << ",kd" << i;
    }
    for (int i = 1; i <= 7; ++i) {
        out << ",tau_ff" << i;
    }
    for (int i = 1; i <= 7; ++i) {
        out << ",tau_cart" << i;
    }
    out << '\n';
}

void signal_handler(int signal) {
    if (signal == SIGINT) {
        if (!keep_running) {
            std::cout << "\nCtrl+C again. Disabling now..." << std::endl;
            abort_home = true;
            return;
        }
        std::cout << "\nCtrl+C detected. Returning to zero, then disabling..." << std::endl;
        keep_running = false;
    }
}

Eigen::Vector3d rotvec_from_matrix(const Eigen::Matrix3d& rotation) {
    Eigen::AngleAxisd aa(rotation);
    double angle = aa.angle();
    if (angle > PI) {
        angle -= 2.0 * PI;
    }
    if (std::abs(angle) < 1e-9) {
        return Eigen::Vector3d::Zero();
    }
    return aa.axis() * angle;
}

Eigen::MatrixXd damped_pseudoinverse(const Eigen::MatrixXd& jacobian, double damping) {
    const int rows = static_cast<int>(jacobian.rows());
    Eigen::MatrixXd jjt = jacobian * jacobian.transpose();
    jjt.diagonal().array() += damping * damping;
    return jacobian.transpose() * jjt.ldlt().solve(Eigen::MatrixXd::Identity(rows, rows));
}

Eigen::MatrixXd torque_null_projector(const Eigen::MatrixXd& jacobian, double damping) {
    const Eigen::MatrixXd j_pinv = damped_pseudoinverse(jacobian, damping);
    const int cols = static_cast<int>(jacobian.cols());
    return Eigen::MatrixXd::Identity(cols, cols) - jacobian.transpose() * j_pinv.transpose();
}

Eigen::MatrixXd preferred_pseudoinverse(const Eigen::MatrixXd& jacobian, const double* preference,
                                        double damping) {
    const int rows = static_cast<int>(jacobian.rows());
    const int cols = static_cast<int>(jacobian.cols());
    Eigen::MatrixXd weighted = jacobian;
    for (int col = 0; col < cols; ++col) {
        weighted.col(col) *= preference[col];
    }
    Eigen::MatrixXd gram = weighted * jacobian.transpose();
    gram.diagonal().array() += damping * damping;
    Eigen::MatrixXd solved =
        jacobian.transpose() * gram.ldlt().solve(Eigen::MatrixXd::Identity(rows, rows));
    for (int row = 0; row < cols; ++row) {
        solved.row(row) *= preference[row];
    }
    return solved;
}

double clip(double value, double limit) {
    if (value > limit) {
        return limit;
    }
    if (value < -limit) {
        return -limit;
    }
    return value;
}

double friction_feedforward(size_t index, double velocity) {
    return kDocFrictionScale * (kFricFc[index] * std::tanh(0.1 * kFricK[index] * velocity) +
                                kFricFv[index] * velocity) +
           kFricFo[index];
}

Eigen::Vector3d smooth_deadzone(const Eigen::Vector3d& vector, double deadzone) {
    const double norm = vector.norm();
    if (deadzone <= 0.0 || norm <= deadzone || norm < 1e-12) {
        return Eigen::Vector3d::Zero();
    }
    return vector * ((norm - deadzone) / norm);
}

Eigen::Matrix<double, 7, 1> cartesian_impedance_torque(const Eigen::MatrixXd& jacobian,
                                                       const Eigen::Vector3d& pos_err,
                                                       const Eigen::Vector3d& rot_err,
                                                       const Eigen::Matrix<double, 6, 1>& twist,
                                                       const Eigen::Vector3d& pos_int,
                                                       const Eigen::Vector3d& rot_int) {
    const Eigen::Vector3d pos_err_use = smooth_deadzone(pos_err, kDocCartPosDeadzone);
    const Eigen::Vector3d rot_err_use = smooth_deadzone(rot_err, kDocCartRotDeadzone);
    Eigen::Matrix<double, 6, 1> twist_use;
    twist_use.head<3>() = smooth_deadzone(twist.head<3>(), kDocCartLinDeadzone);
    twist_use.tail<3>() = smooth_deadzone(twist.tail<3>(), kDocCartAngDeadzone);
    const double kd_pos = kDocCartZeta * 2.0 * std::sqrt(kDocCartKpPos);
    const double kd_rot = kDocCartZeta * 2.0 * std::sqrt(kDocCartKpRot);
    Eigen::Matrix<double, 6, 1> wrench;
    wrench.head<3>() =
        kDocCartKpPos * pos_err_use - kd_pos * twist_use.head<3>() + kDocCartKiPos * pos_int;
    wrench.tail<3>() =
        kDocCartKpRot * rot_err_use - kd_rot * twist_use.tail<3>() + kDocCartKiRot * rot_int;
    for (int i = 0; i < 3; ++i) {
        wrench[i] = clip(wrench[i], kDocCartForcePos);
        wrench[i + 3] = clip(wrench[i + 3], kDocCartForceRot);
    }
    Eigen::Matrix<double, 7, 1> tau = jacobian.transpose() * wrench;
    for (int i = 0; i < 7; ++i) {
        tau[i] = clip(tau[i], kDocCartTauLimit[i]);
    }
    return tau;
}

double doc_task_damping(double ee_lin, double ee_ang) {
    const double lin = std::max(0.0, std::min(1.0, (std::abs(ee_lin) - kDocTaskDampLin) / 0.040));
    const double ang = std::max(0.0, std::min(1.0, (std::abs(ee_ang) - kDocTaskDampAng) / 0.50));
    return kDocTaskDamp * std::max(lin, ang);
}

double doc_nullspace_damping(double null_speed) {
    const double speed = std::abs(null_speed);
    const double low = std::exp(-(speed / 0.12) * (speed / 0.12));
    const double high = 1.0 / (1.0 + std::exp(-(speed - kDocDnsHighSpeed) / 0.12));
    return kDocDnsMid + (kDocDnsLow - kDocDnsMid) * low + (kDocDnsHigh - kDocDnsMid) * high;
}

void read_arm(openarm::can::socket::OpenArm* openarm, std::vector<double>& q,
              std::vector<double>& qd) {
    auto motors = openarm->get_arm().get_motors();
    for (size_t i = 0; i < kArmJointCount; ++i) {
        q[i] = motors[i].get_position();
        qd[i] = motors[i].get_velocity();
    }
}

void hold_gripper(openarm::can::socket::OpenArm* openarm, double gripper_q) {
    auto gripper_motors = openarm->get_gripper().get_motors();
    if (!gripper_motors.empty()) {
        openarm->get_gripper().mit_control_all(
            {openarm::damiao_motor::MITParam{8.0, 0.4, gripper_q, 0.0, 0.0}});
    }
}

const double* default_hold_q(const std::string& arm_side, const std::string& tip_link) {
    const bool left = arm_side == "left_arm";
    const bool v1 = tip_link.find("hand_tcp") != std::string::npos;
    if (v1) {
        return left ? kHoldV1Left : kHoldV1Right;
    }
    return left ? kHoldV2Left : kHoldV2Right;
}

bool joints_arrived(const std::vector<double>& q, const std::vector<double>& qd,
                    const std::vector<double>& q_goal);

bool slew_to_pose(openarm::can::socket::OpenArm* openarm, Dynamics& arm_dynamics,
                  std::vector<double>& q, std::vector<double>& qd, std::vector<double>& gravity,
                  std::vector<double>& q_cmd, const std::vector<double>& q_goal, double gripper_q,
                  const std::chrono::nanoseconds& control_period,
                  std::chrono::steady_clock::time_point& next_tick, bool allow_abort_home) {
    const double dt = 1.0 / FREQUENCY;
    const double max_step = kSlewRadS * dt;
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::milliseconds(static_cast<int>(kMoveTimeoutS * 1000.0));
    while (std::chrono::steady_clock::now() < deadline) {
        if (allow_abort_home && abort_home) {
            return false;
        }
        if (!allow_abort_home && !keep_running) {
            return false;
        }
        read_arm(openarm, q, qd);
        bool cmd_done = true;
        for (size_t i = 0; i < kArmJointCount; ++i) {
            const double delta = q_goal[i] - q_cmd[i];
            if (delta > max_step) {
                q_cmd[i] += max_step;
                cmd_done = false;
            } else if (delta < -max_step) {
                q_cmd[i] -= max_step;
                cmd_done = false;
            } else {
                q_cmd[i] = q_goal[i];
            }
        }
        arm_dynamics.GetGravity(q.data(), gravity.data());
        std::vector<openarm::damiao_motor::MITParam> cmds;
        cmds.reserve(kArmJointCount);
        for (size_t i = 0; i < kArmJointCount; ++i) {
            const double tau_ff = clip(kGravityScale[i] * gravity[i], kEffortLimit[i]);
            cmds.push_back(
                openarm::damiao_motor::MITParam{kMoveKp[i], kMoveKd[i], q_cmd[i], 0.0, tau_ff});
        }
        openarm->get_arm().mit_control_all(cmds);
        hold_gripper(openarm, gripper_q);
        openarm->recv_all();
        if (cmd_done && joints_arrived(q, qd, q_goal)) {
            return true;
        }
        next_tick += control_period;
        const auto now = std::chrono::steady_clock::now();
        if (next_tick < now) {
            next_tick = now;
        }
        std::this_thread::sleep_until(next_tick);
    }
    return false;
}

bool joints_arrived(const std::vector<double>& q, const std::vector<double>& qd,
                    const std::vector<double>& q_goal) {
    for (size_t i = 0; i < kArmJointCount; ++i) {
        if (std::abs(q[i] - q_goal[i]) >= kArriveQ) {
            return false;
        }
        if (std::abs(qd[i]) >= kArriveQd) {
            return false;
        }
    }
    return true;
}
}  // namespace

int main(int argc, char** argv) {
    try {
        std::signal(SIGINT, signal_handler);

        if (argc < 4) {
            std::cerr << "Usage: " << argv[0]
                      << " <left_arm|right_arm> <can_interface> <urdf_path> [tip_link]"
                      << " [q1 q2 q3 q4 q5 q6 q7] [recover|level|doc|contact]" << std::endl;
            return 1;
        }

        const std::string arm_side = argv[1];
        const std::string can_interface = argv[2];
        const std::string urdf_path = argv[3];
        if (arm_side != "left_arm" && arm_side != "right_arm") {
            std::cerr << "[ERROR] arm_side must be left_arm or right_arm" << std::endl;
            return 1;
        }
        if (!std::filesystem::exists(urdf_path)) {
            std::cerr << "[ERROR] URDF not found: " << urdf_path << std::endl;
            return 1;
        }

        const std::string root_link = "openarm_body_link0";
        std::string tip_link;
        if (argc >= 5) {
            tip_link = argv[4];
        } else if (arm_side == "left_arm") {
            tip_link = "openarm_left_ee_base_link";
        } else {
            tip_link = "openarm_right_ee_base_link";
        }

        std::vector<double> q_hold(kArmJointCount, 0.0);
        bool doc_mode = false;
        int q_argc = argc;
        if (argc >= 6) {
            const std::string last = argv[argc - 1];
            if (last == "recover" || last == "doc") {
                doc_mode = last == "doc";
                q_argc = argc - 1;
            }
        }
        if (q_argc >= 12) {
            for (size_t i = 0; i < kArmJointCount; ++i) {
                q_hold[i] = std::atof(argv[5 + static_cast<int>(i)]);
            }
        } else {
            const double* defaults = default_hold_q(arm_side, tip_link);
            for (size_t i = 0; i < kArmJointCount; ++i) {
                q_hold[i] = defaults[i];
            }
        }
        const double* lock_kp = kHoldKp;
        const double* lock_kd = kHoldKd;
        const double correction_gain = kCorrectionGain;
        const double max_correction = kMaxCorrection;
        const double pos_deadzone = kPosDeadzone;
        const double rot_deadzone = kRotDeadzone;
        const double jac_damping = kJacDamping;

        std::cout << "=== OpenArm Pose Hold ===" << std::endl;
        std::cout << "Lock mode      : " << (doc_mode ? "doc" : "recover") << std::endl;
        std::cout << "Arm side       : " << arm_side << std::endl;
        std::cout << "CAN interface  : " << can_interface << std::endl;
        std::cout << "URDF path      : " << urdf_path << std::endl;
        std::cout << "Tip link       : " << tip_link << std::endl;
        std::cout << "Move to the fixed hold pose, then lock the gripper." << std::endl;
        if (doc_mode) {
            std::cout << "After lock, MIT pose stiffness holds the gripper." << std::endl;
            std::cout << "Cartesian impedance is added on the MIT torque path. Kp_pos="
                      << kDocCartKpPos << " Kp_rot=" << kDocCartKpRot << "." << std::endl;
            std::cout << "Cartesian overlay adds a small velocity damping, zeta=" << kDocCartZeta
                      << "." << std::endl;
            std::cout << "Task damping stays quiet at rest, then rises with end-effector speed."
                      << std::endl;
            std::cout << "Cartesian overlay stays quiet inside the rest deadzone, then ramps in."
                      << std::endl;
            std::cout << "Nullspace damping uses N^T and filtered joint velocity. Motor torque is "
                         "not fed back."
                      << std::endl;
            std::cout << "MIT qd_des follows the filtered nullspace velocity." << std::endl;
            std::cout << "Friction feedforward uses the follower tanh model, scale="
                      << kDocFrictionScale << "." << std::endl;
            std::cout << "Coriolis feedforward is off. Rest Cartesian integral is off."
                      << std::endl;
            std::cout << "Nullspace damping D_ns=" << kDocDnsLow << "/" << kDocDnsMid << "/"
                      << kDocDnsHigh << " by speed." << std::endl;
            std::cout << "A 0.5 s watchdog holds the current joints if the loop stalls."
                      << std::endl;
        } else {
            std::cout << "After lock, a push moves the arm, then it returns toward the fixed pose."
                      << std::endl;
        }

        Dynamics arm_dynamics(urdf_path, root_link, tip_link);
        if (!arm_dynamics.Init()) {
            std::cerr << "[ERROR] Failed to initialize dynamics" << std::endl;
            return 1;
        }

        openarm::can::socket::OpenArm* openarm =
            openarm_init::OpenArmInitializer::initialize_openarm(can_interface, true);

        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        const auto control_period =
            std::chrono::nanoseconds(static_cast<int64_t>(1'000'000'000.0 / FREQUENCY));
        auto next_tick = std::chrono::steady_clock::now();

        std::vector<double> q(kArmJointCount, 0.0);
        std::vector<double> qd(kArmJointCount, 0.0);
        std::vector<double> gravity(kArmJointCount, 0.0);
        std::vector<double> coriolis(kArmJointCount, 0.0);
        std::vector<double> qd_filt_raw(kArmJointCount, 0.0);
        std::vector<double> q_cmd(kArmJointCount, 0.0);

        auto motors = openarm->get_arm().get_motors();
        if (motors.size() < kArmJointCount) {
            std::cerr << "[ERROR] expected 7 arm motors" << std::endl;
            openarm->disable_all();
            return 1;
        }
        read_arm(openarm, q, qd);
        q_cmd = q;
        double gripper_q = 0.0;
        auto gripper_motors = openarm->get_gripper().get_motors();
        if (!gripper_motors.empty()) {
            gripper_q = gripper_motors[0].get_position();
        }

        if (doc_mode) {
            Eigen::Matrix3d rotation_nominal;
            Eigen::Vector3d position_nominal;
            arm_dynamics.GetEECordinate(q_hold.data(), rotation_nominal, position_nominal);
            const Eigen::AngleAxisd pitch_up(-kDocLevelPitchUpRad, Eigen::Vector3d::UnitY());
            const Eigen::Matrix3d rotation_target = pitch_up.toRotationMatrix() * rotation_nominal;
            for (int step = 0; step < 12; ++step) {
                Eigen::Matrix3d rotation_now;
                Eigen::Vector3d position_now;
                arm_dynamics.GetEECordinate(q_hold.data(), rotation_now, position_now);
                const Eigen::Vector3d pos_err = position_nominal - position_now;
                const Eigen::Vector3d rot_err =
                    rotvec_from_matrix(rotation_target * rotation_now.transpose());
                if (pos_err.norm() < 1e-5 && rot_err.norm() < 1e-4) {
                    break;
                }
                Eigen::MatrixXd jacobian;
                arm_dynamics.GetJacobian(q_hold.data(), jacobian);
                Eigen::Matrix<double, 6, 1> err;
                err.head<3>() = pos_err;
                err.tail<3>() = rot_err;
                const Eigen::VectorXd dq = damped_pseudoinverse(jacobian, 0.01) * err;
                for (int i = 0; i < 7; ++i) {
                    q_hold[static_cast<size_t>(i)] += clip(dq[i], 0.08);
                }
            }
        }

        std::cout << "Moving to hold pose";
        for (size_t i = 0; i < kArmJointCount; ++i) {
            std::cout << " " << q_hold[i];
        }
        std::cout << std::endl;

        const double dt = 1.0 / FREQUENCY;
        const double max_step = kSlewRadS * dt;
        const auto move_deadline =
            std::chrono::steady_clock::now() +
            std::chrono::milliseconds(static_cast<int>(kMoveTimeoutS * 1000.0));
        auto last_move_print = std::chrono::steady_clock::now();
        bool reached = false;
        while (keep_running && std::chrono::steady_clock::now() < move_deadline) {
            read_arm(openarm, q, qd);
            bool cmd_done = true;
            for (size_t i = 0; i < kArmJointCount; ++i) {
                const double delta = q_hold[i] - q_cmd[i];
                if (delta > max_step) {
                    q_cmd[i] += max_step;
                    cmd_done = false;
                } else if (delta < -max_step) {
                    q_cmd[i] -= max_step;
                    cmd_done = false;
                } else {
                    q_cmd[i] = q_hold[i];
                }
            }
            arm_dynamics.GetGravity(q.data(), gravity.data());
            std::vector<openarm::damiao_motor::MITParam> cmds;
            cmds.reserve(kArmJointCount);
            for (size_t i = 0; i < kArmJointCount; ++i) {
                const double tau_ff = clip(kGravityScale[i] * gravity[i], kEffortLimit[i]);
                cmds.push_back(
                    openarm::damiao_motor::MITParam{kMoveKp[i], kMoveKd[i], q_cmd[i], 0.0, tau_ff});
            }
            openarm->get_arm().mit_control_all(cmds);
            hold_gripper(openarm, gripper_q);
            openarm->recv_all();

            const auto now_print = std::chrono::steady_clock::now();
            if (now_print - last_move_print >= std::chrono::seconds(1)) {
                double max_err = 0.0;
                for (size_t i = 0; i < kArmJointCount; ++i) {
                    max_err = std::max(max_err, std::abs(q[i] - q_hold[i]));
                }
                std::cout << "  approach |dq|=" << max_err << " rad" << std::endl;
                last_move_print = now_print;
            }
            if (cmd_done && joints_arrived(q, qd, q_hold)) {
                reached = true;
                break;
            }

            next_tick += control_period;
            const auto now = std::chrono::steady_clock::now();
            if (next_tick < now) {
                next_tick = now;
            }
            std::this_thread::sleep_until(next_tick);
        }

        auto home_then_disable = [&]() {
            if (!abort_home) {
                std::cout << "Returning to zero pose..." << std::endl;
                read_arm(openarm, q, qd);
                q_cmd = q;
                std::vector<double> q_zero(kArmJointCount, 0.0);
                if (!slew_to_pose(openarm, arm_dynamics, q, qd, gravity, q_cmd, q_zero, gripper_q,
                                  control_period, next_tick, true)) {
                    std::cerr << "[WARN] zero pose was not reached" << std::endl;
                }
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            openarm->disable_all();
            openarm->recv_all();
            delete openarm;
        };

        if (!keep_running) {
            home_then_disable();
            return 0;
        }
        if (!reached) {
            std::cerr << "[ERROR] did not reach the hold pose" << std::endl;
            home_then_disable();
            return 1;
        }

        std::vector<double> q_lock = q;
        std::cout << "Settling at the hold pose..." << std::endl;
        const auto settle_deadline = std::chrono::steady_clock::now() +
                                     std::chrono::milliseconds(static_cast<int>(kSettleS * 1000.0));
        while (keep_running && std::chrono::steady_clock::now() < settle_deadline) {
            read_arm(openarm, q, qd);
            arm_dynamics.GetGravity(q.data(), gravity.data());
            std::vector<openarm::damiao_motor::MITParam> cmds;
            cmds.reserve(kArmJointCount);
            for (size_t i = 0; i < kArmJointCount; ++i) {
                const double tau_ff = clip(kGravityScale[i] * gravity[i], kEffortLimit[i]);
                cmds.push_back(openarm::damiao_motor::MITParam{kLockKp[i], kLockKd[i], q_lock[i],
                                                               0.0, tau_ff});
            }
            openarm->get_arm().mit_control_all(cmds);
            hold_gripper(openarm, gripper_q);
            openarm->recv_all();
            next_tick += control_period;
            const auto now = std::chrono::steady_clock::now();
            if (next_tick < now) {
                next_tick = now;
            }
            std::this_thread::sleep_until(next_tick);
        }

        read_arm(openarm, q, qd);
        arm_dynamics.GetGravity(q.data(), gravity.data());
        Eigen::Matrix3d r_des;
        Eigen::Vector3d p_des;
        arm_dynamics.GetEECordinate(q.data(), r_des, p_des);
        std::cout << "Locked position: " << p_des.transpose() << std::endl;
        if (doc_mode) {
            std::cout << "Locked the arrived pose." << std::endl;
        }

        std::filesystem::create_directories(kLogDir);
        const std::string stamp = log_stamp();
        const std::string mode_name = doc_mode ? "doc" : "recover";
        const std::filesystem::path csv_path =
            std::filesystem::path(kLogDir) / (mode_name + "_" + stamp + ".csv");
        const std::filesystem::path param_path =
            std::filesystem::path(kLogDir) / (mode_name + "_" + stamp + "_params.txt");
        std::ofstream csv_log(csv_path);
        std::ofstream param_log(param_path);
        int log_samples = 0;
        if (!csv_log) {
            std::cerr << "[WARN] Could not open log file: " << csv_path << std::endl;
        } else {
            write_csv_header(csv_log);
            std::cout << "Logging to " << csv_path << std::endl;
        }
        if (param_log) {
            param_log << "mode=" << mode_name << '\n'
                      << "arm_side=" << arm_side << '\n'
                      << "tip_link=" << tip_link << '\n'
                      << "frequency=" << FREQUENCY << '\n'
                      << "kp=";
            const double* log_kp = doc_mode ? kDocKp : lock_kp;
            const double* log_kd = doc_mode ? kDocKd : lock_kd;
            for (size_t i = 0; i < kArmJointCount; ++i) {
                param_log << (i == 0 ? "" : " ") << log_kp[i];
            }
            param_log << "\nkd=";
            for (size_t i = 0; i < kArmJointCount; ++i) {
                param_log << (i == 0 ? "" : " ") << log_kd[i];
            }
            param_log << "\ncart_kp_pos=" << kDocCartKpPos << "\ncart_kp_rot=" << kDocCartKpRot
                      << "\nlevel_pitch_up_deg="
                      << (doc_mode ? kDocLevelPitchUpRad * 180.0 / 3.141592653589793 : 0.0)
                      << "\ncart_zeta=" << kDocCartZeta << "\ncart_tau_rate=" << kDocCartTauRate
                      << "\ncorr_gain=" << (doc_mode ? kDocCorrGain : correction_gain)
                      << "\nfriction_scale=" << kDocFrictionScale
                      << "\ncoriolis_scale=" << kDocCoriolisScale
                      << "\ncart_ki_pos=" << kDocCartKiPos << "\ncart_ki_rot=" << kDocCartKiRot
                      << "\nvel_alpha=" << kDocVelAlpha << "\ntwist_alpha=" << kDocCartTwistAlpha
                      << "\ndns=" << kDocDnsLow << "/" << kDocDnsMid << "/" << kDocDnsHigh
                      << "\ndns_high_speed=" << kDocDnsHighSpeed << "\ntask_damp=" << kDocTaskDamp
                      << "\nrunaway_qd=" << kDocRunawayQd << "\nrunaway_ang=" << kDocRunawayAng
                      << "\nrunaway_wrist_qd=" << kDocRunawayWristQd << "\nhold_q=";
            for (size_t i = 0; i < kArmJointCount; ++i) {
                param_log << (i == 0 ? "" : " ") << q_hold[i];
            }
            param_log << "\nlocked_p=" << p_des.transpose() << '\n';
            param_log.close();
        }
        {
            std::ofstream latest(std::filesystem::path(kLogDir) / "latest.txt");
            latest << csv_path << '\n' << param_path << '\n';
        }

        bool holding_shake = false;
        int shake_release = 0;
        int runaway_count = 0;
        bool watchdog_hold = false;
        Eigen::VectorXd qd_filt = Eigen::VectorXd::Zero(7);
        Eigen::Matrix<double, 6, 1> twist_cart = Eigen::Matrix<double, 6, 1>::Zero();
        Eigen::Matrix<double, 7, 1> tau_cart_prev = Eigen::Matrix<double, 7, 1>::Zero();
        Eigen::Vector3d pos_int = Eigen::Vector3d::Zero();
        Eigen::Vector3d rot_int = Eigen::Vector3d::Zero();
        const auto lock_started = std::chrono::steady_clock::now();
        auto last_print = std::chrono::steady_clock::now();
        auto last_loop = std::chrono::steady_clock::now();
        while (keep_running) {
            read_arm(openarm, q, qd);

            arm_dynamics.GetGravity(q.data(), gravity.data());
            Eigen::MatrixXd jacobian;
            arm_dynamics.GetJacobian(q.data(), jacobian);
            Eigen::Matrix3d rotation;
            Eigen::Vector3d position;
            arm_dynamics.GetEECordinate(q.data(), rotation, position);

            const Eigen::Vector3d pos_err = p_des - position;
            const Eigen::Vector3d rot_err = rotvec_from_matrix(r_des * rotation.transpose());
            double max_qd = 0.0;
            for (size_t i = 0; i < kArmJointCount; ++i) {
                max_qd = std::max(max_qd, std::abs(qd[i]));
            }
            Eigen::VectorXd qd_vec = Eigen::Map<Eigen::VectorXd>(qd.data(), 7);
            const Eigen::Matrix<double, 6, 1> twist = jacobian * qd_vec;
            const double ee_lin = twist.head<3>().norm();
            const double ee_ang = twist.tail<3>().norm();
            // Gentle swivel can raise joint speed. Freeze doc only on sustained
            // runaway, not on a single spike that felt like a stick.
            const bool runaway_sample = max_qd >= kDocRunawayQd || ee_ang >= kDocRunawayAng ||
                                        std::abs(qd[5]) >= kDocRunawayWristQd ||
                                        std::abs(qd[6]) >= kDocRunawayWristQd;
            if (doc_mode) {
                if (runaway_sample) {
                    ++runaway_count;
                } else if (runaway_count > 0) {
                    --runaway_count;
                }
            }
            const bool shaking_now =
                doc_mode ? (runaway_count >= kDocRunawayCycles) : (max_qd >= kShakeQd);
            const bool shake_slow =
                doc_mode ? (max_qd < kShakeReleaseQd && ee_ang < 0.40) : (max_qd < kShakeReleaseQd);

            std::vector<openarm::damiao_motor::MITParam> cmds;
            cmds.reserve(kArmJointCount);
            double log_dns = 0.0;
            double log_task_damp = 0.0;
            std::vector<double> log_tau_cart(kArmJointCount, 0.0);
            const auto now_loop = std::chrono::steady_clock::now();
            const double loop_gap = std::chrono::duration<double>(now_loop - last_loop).count();
            last_loop = now_loop;
            qd_filt = (1.0 - kDocVelAlpha) * qd_filt + kDocVelAlpha * qd_vec;
            for (size_t i = 0; i < kArmJointCount; ++i) {
                qd_filt_raw[i] = qd_filt[static_cast<int>(i)];
            }
            arm_dynamics.GetCoriolis(q.data(), qd_filt_raw.data(), coriolis.data());
            if (doc_mode && loop_gap > kDocWatchdogS) {
                if (!watchdog_hold) {
                    std::cout << "Control loop stalled; holding the current joints." << std::endl;
                    watchdog_hold = true;
                    q_lock = q;
                }
                tau_cart_prev.setZero();
                twist_cart.setZero();
                pos_int.setZero();
                rot_int.setZero();
                for (size_t i = 0; i < kArmJointCount; ++i) {
                    const double tau_ff = clip(kGravityScale[i] * gravity[i], kEffortLimit[i]);
                    cmds.push_back(openarm::damiao_motor::MITParam{kLockKp[i], kLockKd[i],
                                                                   q_lock[i], 0.0, tau_ff});
                }
            } else if (shaking_now) {
                watchdog_hold = false;
                if (!holding_shake) {
                    std::cout << (doc_mode ? "Speed ran away; holding the current joints."
                                           : "Joint speed jumped; holding the current joints.")
                              << std::endl;
                    holding_shake = true;
                    q_lock = q;
                }
                shake_release = 0;
                tau_cart_prev.setZero();
                twist_cart.setZero();
                pos_int.setZero();
                rot_int.setZero();
                for (size_t i = 0; i < kArmJointCount; ++i) {
                    const double tau_ff = clip(kGravityScale[i] * gravity[i], kEffortLimit[i]);
                    cmds.push_back(openarm::damiao_motor::MITParam{kLockKp[i], kLockKd[i],
                                                                   q_lock[i], 0.0, tau_ff});
                }
            } else if (holding_shake) {
                if (shake_slow) {
                    ++shake_release;
                } else {
                    shake_release = 0;
                }
                if (shake_release < kShakeReleaseCycles) {
                    tau_cart_prev.setZero();
                    twist_cart.setZero();
                    pos_int.setZero();
                    rot_int.setZero();
                    for (size_t i = 0; i < kArmJointCount; ++i) {
                        const double tau_ff = clip(kGravityScale[i] * gravity[i], kEffortLimit[i]);
                        cmds.push_back(openarm::damiao_motor::MITParam{kLockKp[i], kLockKd[i],
                                                                       q_lock[i], 0.0, tau_ff});
                    }
                } else {
                    holding_shake = false;
                }
            }
            if (!holding_shake && !shaking_now && !(doc_mode && loop_gap > kDocWatchdogS)) {
                if (doc_mode) {
                    watchdog_hold = false;
                    Eigen::Matrix<double, 6, 1> err;
                    err.head<3>() = pos_err;
                    err.tail<3>() = rot_err;
                    Eigen::VectorXd dq = Eigen::VectorXd::Zero(7);
                    if (pos_err.norm() >= kDocPosDeadzone || rot_err.norm() >= kDocRotDeadzone) {
                        Eigen::Matrix<double, 6, 1> weights;
                        weights << kDocPosWeight, kDocPosWeight, kDocPosWeight, kDocRotWeight,
                            kDocRotWeight, kDocRotWeight;
                        Eigen::MatrixXd weighted_jacobian = jacobian;
                        Eigen::Matrix<double, 6, 1> weighted_error = err;
                        for (int row = 0; row < 6; ++row) {
                            weighted_jacobian.row(row) *= weights[row];
                            weighted_error[row] *= weights[row];
                        }
                        dq = kDocCorrGain *
                             (preferred_pseudoinverse(weighted_jacobian, kDocJointPreference,
                                                      kDocJacDamping) *
                              weighted_error);
                        for (int i = 0; i < 7; ++i) {
                            dq[i] = clip(dq[i], kDocMaxCorrection);
                        }
                    }
                    const Eigen::MatrixXd j_pinv = damped_pseudoinverse(jacobian, kDocJacDamping);
                    const Eigen::MatrixXd null =
                        Eigen::MatrixXd::Identity(7, 7) - j_pinv * jacobian;
                    const Eigen::MatrixXd null_tau =
                        torque_null_projector(jacobian, kDocJacDamping);
                    const Eigen::VectorXd qd_null_damp = null * qd_filt;
                    const Eigen::VectorXd tau_null_damp = null_tau * qd_filt;
                    const Eigen::VectorXd qd_task = qd_filt - qd_null_damp;
                    const double dns = doc_nullspace_damping(qd_null_damp.norm());
                    const double task_damp = doc_task_damping(ee_lin, ee_ang);
                    log_dns = dns;
                    log_task_damp = task_damp;
                    const Eigen::Matrix<double, 6, 1> twist_filt = jacobian * qd_filt;
                    twist_cart =
                        (1.0 - kDocCartTwistAlpha) * twist_cart + kDocCartTwistAlpha * twist_filt;
                    const double dt = std::chrono::duration<double>(control_period).count();
                    if (kDocCartKiPos <= 0.0 && kDocCartKiRot <= 0.0) {
                        pos_int.setZero();
                        rot_int.setZero();
                    } else if (max_qd < kDocCartIntRestQd && ee_ang < kDocCartIntRestW) {
                        pos_int += pos_err * dt;
                        rot_int += rot_err * dt;
                    } else {
                        pos_int *= kDocCartIntLeak;
                        rot_int *= kDocCartIntLeak;
                    }
                    if (kDocCartKiPos > 0.0) {
                        const double pos_int_limit = kDocCartIntForcePos / kDocCartKiPos;
                        if (pos_int.norm() > pos_int_limit) {
                            pos_int *= pos_int_limit / pos_int.norm();
                        }
                    }
                    if (kDocCartKiRot > 0.0) {
                        const double rot_int_limit = kDocCartIntForceRot / kDocCartKiRot;
                        if (rot_int.norm() > rot_int_limit) {
                            rot_int *= rot_int_limit / rot_int.norm();
                        }
                    }
                    Eigen::Matrix<double, 7, 1> tau_cart = cartesian_impedance_torque(
                        jacobian, pos_err, rot_err, twist_cart, pos_int, rot_int);
                    const double ramp =
                        std::min(1.0, std::chrono::duration<double>(
                                          std::chrono::steady_clock::now() - lock_started)
                                              .count() /
                                          kDocCartRampS);
                    const double tau_step = kDocCartTauRate * dt;
                    tau_cart *= ramp;
                    for (int i = 0; i < 7; ++i) {
                        const double delta = clip(tau_cart[i] - tau_cart_prev[i], tau_step);
                        tau_cart[i] = tau_cart_prev[i] + delta;
                    }
                    tau_cart_prev = tau_cart;
                    for (size_t i = 0; i < kArmJointCount; ++i) {
                        log_tau_cart[i] = tau_cart[static_cast<int>(i)];
                    }
                    for (size_t i = 0; i < kArmJointCount; ++i) {
                        const double tau_cor =
                            clip(kDocCoriolisScale * coriolis[i], kDocCoriolisLimit);
                        const double tau_ff =
                            clip(kGravityScale[i] * gravity[i] + tau_cor +
                                     friction_feedforward(i, qd_filt[static_cast<int>(i)]) -
                                     dns * tau_null_damp[static_cast<int>(i)] -
                                     task_damp * qd_task[static_cast<int>(i)] +
                                     tau_cart[static_cast<int>(i)],
                                 kEffortLimit[i]);
                        const double q_des = q[i] + dq[static_cast<int>(i)];
                        const double qd_des =
                            clip(qd_null_damp[static_cast<int>(i)], kDocQdDesLimit);
                        cmds.push_back(openarm::damiao_motor::MITParam{kDocKp[i], kDocKd[i], q_des,
                                                                       qd_des, tau_ff});
                    }
                } else {
                    holding_shake = false;
                    watchdog_hold = false;
                    Eigen::Matrix<double, 6, 1> err;
                    err.head<3>() = pos_err;
                    err.tail<3>() = rot_err;
                    const Eigen::MatrixXd j_pinv = damped_pseudoinverse(jacobian, jac_damping);
                    Eigen::VectorXd dq = Eigen::VectorXd::Zero(7);
                    if (pos_err.norm() >= pos_deadzone || rot_err.norm() >= rot_deadzone) {
                        dq = correction_gain * (j_pinv * err);
                        for (int i = 0; i < 7; ++i) {
                            dq[i] = clip(dq[i], max_correction);
                        }
                    }
                    const Eigen::MatrixXd null =
                        Eigen::MatrixXd::Identity(7, 7) - j_pinv * jacobian;
                    const Eigen::VectorXd qd_null = null * qd_vec;
                    for (size_t i = 0; i < kArmJointCount; ++i) {
                        const double tau_ff = clip(kGravityScale[i] * gravity[i], kEffortLimit[i]);
                        const double q_des = q[i] + dq[static_cast<int>(i)];
                        cmds.push_back(openarm::damiao_motor::MITParam{
                            lock_kp[i], lock_kd[i], q_des, qd_null[static_cast<int>(i)], tau_ff});
                    }
                }
            }
            openarm->get_arm().mit_control_all(cmds);
            hold_gripper(openarm, gripper_q);
            openarm->recv_all();

            if (csv_log) {
                const double t_log =
                    std::chrono::duration<double>(std::chrono::steady_clock::now() - lock_started)
                        .count();
                csv_log << t_log << ',' << ((holding_shake || shaking_now) ? 1 : 0) << ','
                        << (watchdog_hold ? 1 : 0) << ',' << runaway_count << ','
                        << pos_err.norm() * 1000.0 << ',' << rot_err.norm() << ',' << ee_lin << ','
                        << ee_ang << ',' << max_qd << ',' << log_dns << ',' << log_task_damp;
                write_csv_values(csv_log, q);
                write_csv_values(csv_log, qd);
                for (int i = 0; i < 7; ++i) {
                    csv_log << ',' << qd_filt[i];
                }
                csv_log << ',' << position.x() << ',' << position.y() << ',' << position.z() << ','
                        << rot_err.x() << ',' << rot_err.y() << ',' << rot_err.z();
                for (size_t i = 0; i < kArmJointCount; ++i) {
                    csv_log << ',' << (i < cmds.size() ? cmds[i].q : 0.0);
                }
                for (size_t i = 0; i < kArmJointCount; ++i) {
                    csv_log << ',' << (i < cmds.size() ? cmds[i].dq : 0.0);
                }
                for (size_t i = 0; i < kArmJointCount; ++i) {
                    csv_log << ',' << (i < cmds.size() ? cmds[i].kp : 0.0);
                }
                for (size_t i = 0; i < kArmJointCount; ++i) {
                    csv_log << ',' << (i < cmds.size() ? cmds[i].kd : 0.0);
                }
                for (size_t i = 0; i < kArmJointCount; ++i) {
                    csv_log << ',' << (i < cmds.size() ? cmds[i].tau : 0.0);
                }
                write_csv_values(csv_log, log_tau_cart);
                csv_log << '\n';
                ++log_samples;
                if (log_samples % 50 == 0) {
                    csv_log.flush();
                }
            }

            const auto now_print = std::chrono::steady_clock::now();
            if (now_print - last_print >= std::chrono::seconds(1)) {
                std::cout << "|dp|=" << pos_err.norm() * 1000.0 << " mm  |dR|=" << rot_err.norm()
                          << " rad  |qd|=" << max_qd << "  |v|=" << ee_lin << "  |w|=" << ee_ang;
                std::cout << std::endl;
                last_print = now_print;
            }

            next_tick += control_period;
            const auto now = std::chrono::steady_clock::now();
            if (next_tick < now) {
                next_tick = now;
            }
            std::this_thread::sleep_until(next_tick);
        }

        if (csv_log) {
            csv_log.flush();
            csv_log.close();
            std::cout << "Saved " << log_samples << " samples to " << csv_path << std::endl;
        }

        home_then_disable();
    } catch (const std::exception& e) {
        std::cerr << e.what() << std::endl;
        return 1;
    }
    return 0;
}
