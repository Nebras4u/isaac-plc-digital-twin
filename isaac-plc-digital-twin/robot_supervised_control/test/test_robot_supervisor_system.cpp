// Tests for RobotSupervisorSystem driven through its real read()/write() cycle.
//
// The system is configured without a ros2_control resource manager (via
// RobotSupervisorSystemTestPeer) and talks to a MockTransport, so every
// assertion about "what ROS asked the PLC to do" is made on the frames that
// actually reached the (mock) PLC. The mock PLC does NOT react to requests:
// tests move its state explicitly (FAULT, ESTOP, ...) to model the PLC.

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <thread>
#include <vector>

#include <hardware_interface/hardware_info.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/state.hpp>

#include "mock_plc_transport.hpp"
#include "robot_supervised_control/robot_supervisor_system.hpp"

using namespace std::chrono_literals;

namespace robot_supervised_control
{

// Declared a friend in robot_supervisor_system.hpp. It exists only in test code.
class RobotSupervisorSystemTestPeer
{
public:
  using S = RobotSupervisorSystem;

  static void set_info(S & s, const hardware_interface::HardwareInfo & i) {s.info_ = i;}
  static hardware_interface::CallbackReturn configure(S & s) {return s.configure_from_info();}
  static void set_transport(S & s, std::unique_ptr<PlcTransport> t) {s.rt_.set_transport(std::move(t));}
  static RtExecutor & rt(S & s) {return s.rt_;}

  // Command interfaces (what the controller writes).
  static double & axis_enable(S & s) {return s.hw_axis_enable_;}
  static double & estop(S & s) {return s.hw_estop_;}
  static double & reset(S & s) {return s.hw_reset_;}
  static std::array<double, kNumJoints> & commands(S & s) {return s.hw_commands_rad_;}

  // State interfaces (what the controller reads).
  static double comm_ok(const S & s) {return s.hw_comm_ok_;}
  static double plc_state(const S & s) {return s.hw_plc_state_;}
  static double plc_estop(const S & s) {return s.hw_plc_estop_;}
  static double rt_alive(const S & s) {return s.hw_rt_alive_;}
  static const std::array<double, kNumJoints> & positions(const S & s) {return s.hw_positions_rad_;}
};

namespace
{
using Peer = RobotSupervisorSystemTestPeer;
using namespace test_support;
using Params = std::map<std::string, std::string>;
using CB = hardware_interface::CallbackReturn;

constexpr double kStateUnknown = -1.0;  // published on safety/plc_state while the link is down

Params base_params()
{
  return {
    {"period_s", "0.010"},
    {"hb_timeout_s", "0.100"},
    {"cmd_stale_timeout_s", "0.100"},
    {"recv_timeout_ms", "20"},
    {"send_timeout_ms", "20"},
    {"connect_timeout_s", "2.0"},
    // Long tolerance: tests that exercise a degraded link must not be cut short
    // by the hardware ERROR. The ERROR tests override it.
    {"comm_loss_tolerance_s", "5.0"},
    {"soft_min_deg", "-180,-180,-180,-180,-180,-180"},
    {"soft_max_deg", "180,180,180,180,180,180"},
  };
}

Params production_params()
{
  auto p = base_params();
  p["production_mode"] = "true";
  p["enable_rt"] = "true";
  p["require_rt"] = "true";
  p["rt_priority"] = "50";
  p["rt_cpu_core"] = "0";  // core 0 always exists
  p["require_session_echo"] = "true";
  p["max_consecutive_violations"] = "3";
  return p;
}

hardware_interface::HardwareInfo make_info(const Params & params, size_t n_joints = kNumJoints)
{
  hardware_interface::HardwareInfo info;
  info.joints.resize(n_joints);
  for (size_t i = 0; i < n_joints; ++i) {
    info.joints[i].name = "joint_a" + std::to_string(i + 1);
  }
  for (const auto & [k, v] : params) {
    info.hardware_parameters[k] = v;
  }
  return info;
}

class SupervisorTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    if (!rclcpp::ok()) {
      rclcpp::init(0, nullptr);
    }
  }

  void TearDown() override
  {
    if (sys_) {
      sys_->on_deactivate(rclcpp_lifecycle::State());
    }
  }

  // Builds a system with an injected mock PLC and runs configure_from_info().
  CB configure(const Params & params, size_t n_joints = kNumJoints)
  {
    sys_ = std::make_unique<RobotSupervisorSystem>();
    auto m = std::make_unique<MockTransport>();
    mock_ = m.get();
    Peer::set_transport(*sys_, std::move(m));
    Peer::set_info(*sys_, make_info(params, n_joints));
    return Peer::configure(*sys_);
  }

  bool setup(const Params & params) {return configure(params) == CB::SUCCESS;}

  bool activate()
  {
    return sys_->on_activate(rclcpp_lifecycle::State()) == CB::SUCCESS;
  }

  // One controller-manager cycle: read() then write().
  hardware_interface::return_type cycle()
  {
    const rclcpp::Time t(0, 0);
    const auto d = rclcpp::Duration::from_seconds(0.01);
    const auto r = sys_->read(t, d);
    (void)sys_->write(t, d);
    return r;
  }

  void run_for(std::chrono::milliseconds duration)
  {
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end) {
      cycle();
      std::this_thread::sleep_for(5ms);
    }
  }

  template<typename Pred>
  bool wait_cycles(Pred p, std::chrono::milliseconds timeout = 2000ms)
  {
    const auto end = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < end) {
      cycle();
      if (p()) {return true;}
      std::this_thread::sleep_for(5ms);
    }
    return p();
  }

  // Runs cycles until read() reports a healthy link.
  bool settle()
  {
    return wait_cycles([&] {return Peer::comm_ok(*sys_) == 1.0;});
  }

  // Falling edge first, then the rising edge that actually requests Enable.
  bool enable_motion()
  {
    Peer::axis_enable(*sys_) = 0.0;
    run_for(50ms);
    Peer::axis_enable(*sys_) = 1.0;
    return wait_cycles([&] {return last_is(is_enable);});
  }

  template<typename F>
  bool last_is(F f)
  {
    ProposalMsg p;
    return mock_->last_proposal(p) && f(p);
  }

  // True if frames were written since `mark` and none of them requests Enable.
  bool no_enable_since(size_t mark)
  {
    const auto frames = mock_->written_since(mark);
    if (frames.empty()) {return false;}
    for (const auto & w : frames) {
      ProposalMsg p;
      if (!decode_frame(w, p) || is_enable(p)) {return false;}
    }
    return true;
  }

  std::unique_ptr<RobotSupervisorSystem> sys_;
  MockTransport * mock_{nullptr};
};

// ───────────────────────── Interfaces ─────────────────────────

TEST_F(SupervisorTest, ExportedInterfacesMatchControllerAssumptions)
{
  ASSERT_TRUE(setup(base_params()));

  const auto si = sys_->export_state_interfaces();
  ASSERT_EQ(si.size(), 27u);  // 12 joint interfaces + 15 safety interfaces

  for (size_t i = 0; i < kNumJoints; ++i) {
    const std::string j = "joint_a" + std::to_string(i + 1);
    EXPECT_EQ(si[2 * i].get_name(), j + "/position");
    EXPECT_EQ(si[2 * i + 1].get_name(), j + "/velocity");
  }
  // RobotCartesianRtController addresses these three by index.
  EXPECT_EQ(si[12].get_name(), "safety/comm_ok");
  EXPECT_EQ(si[13].get_name(), "safety/plc_state");
  EXPECT_EQ(si[14].get_name(), "safety/plc_axis_enable");

  std::set<std::string> names;
  for (const auto & s : si) {names.insert(s.get_name());}
  EXPECT_EQ(names.size(), si.size()) << "duplicate state interface names";

  const auto ci = sys_->export_command_interfaces();
  ASSERT_EQ(ci.size(), 9u);
  EXPECT_EQ(ci[6].get_name(), "safety/axis_enable");
  EXPECT_EQ(ci[7].get_name(), "safety/estop");
  EXPECT_EQ(ci[8].get_name(), "safety/reset");
}

// ───────────────────────── on_init ─────────────────────────

TEST_F(SupervisorTest, ProductionProfileWithAllPropertiesIsAccepted)
{
  EXPECT_EQ(configure(production_params()), CB::SUCCESS);
}

TEST_F(SupervisorTest, NonProductionFallsBackToDefaultLimits)
{
  auto p = base_params();
  p.erase("soft_min_deg");
  p.erase("soft_max_deg");
  EXPECT_EQ(configure(p), CB::SUCCESS);
}

TEST_F(SupervisorTest, OnInitRejectsUnsafeOrMalformedConfigurations)
{
  struct Case
  {
    const char * name;
    Params params;
    size_t joints;
  };
  std::vector<Case> cases;
  auto add = [&](const char * name, Params p, size_t joints = kNumJoints) {
      cases.push_back({name, std::move(p), joints});
    };
  auto with = [](Params p, const std::string & k, const std::string & v) {
      p[k] = v;
      return p;
    };
  auto without = [](Params p, const std::string & k) {
      p.erase(k);
      return p;
    };

  add("five joints", base_params(), 5);
  add("production: no explicit limits",
    without(without(production_params(), "soft_min_deg"), "soft_max_deg"));
  add("production: fail_on_comm_loss=false", with(production_params(), "fail_on_comm_loss", "false"));
  add("production: RT scheduling not required", with(production_params(), "require_rt", "false"));
  add("production: RT scheduling disabled", with(production_params(), "enable_rt", "false"));
  add("production: no session echo", with(production_params(), "require_session_echo", "false"));
  add("production: no violation guard", with(production_params(), "max_consecutive_violations", "0"));
  add("negative comm-loss tolerance", with(base_params(), "comm_loss_tolerance_s", "-1"));
  add("zero CRC streak", with(base_params(), "max_consecutive_crc_errors", "0"));
  add("negative violation streak", with(base_params(), "max_consecutive_violations", "-1"));
  add("only soft_min_deg", without(base_params(), "soft_max_deg"));
  add("soft limits with wrong count", with(base_params(), "soft_min_deg", "-1,-1,-1"));
  add("soft limits not numeric", with(base_params(), "soft_min_deg", "a,b,c,d,e,f"));
  add("soft_min >= soft_max", with(with(base_params(), "soft_min_deg", "10,10,10,10,10,10"), "soft_max_deg", "10,10,10,10,10,10"));
  add("transport timeout above half the heartbeat", with(base_params(), "recv_timeout_ms", "60"));

  for (const auto & c : cases) {
    SCOPED_TRACE(c.name);
    EXPECT_EQ(configure(c.params, c.joints), CB::ERROR);
  }
}

// ───────────────────────── Activation ─────────────────────────

TEST_F(SupervisorTest, ActivationStartsFromActualPoseWithMotionDisabled)
{
  ASSERT_TRUE(setup(base_params()));
  const std::array<double, kNumJoints> pose{{10.0, -20.0, 30.0, -40.0, 50.0, -60.0}};
  mock_->set_actual_pos_deg(pose);

  ASSERT_TRUE(activate());
  ASSERT_TRUE(settle());

  for (size_t i = 0; i < kNumJoints; ++i) {
    EXPECT_NEAR(Peer::positions(*sys_)[i], pose[i] * kDegToRad, 1e-9) << "joint " << i;
    EXPECT_NEAR(Peer::commands(*sys_)[i], pose[i] * kDegToRad, 1e-9) << "command must start at the pose";
  }
  EXPECT_EQ(Peer::rt_alive(*sys_), 1.0);
  EXPECT_EQ(Peer::axis_enable(*sys_), 0.0);

  run_for(150ms);
  EXPECT_TRUE(no_enable_since(0)) << "Enable sent without any request";
}

TEST_F(SupervisorTest, EnableHeldFromActivationIsIgnoredUntilFallingEdge)
{
  ASSERT_TRUE(setup(base_params()));
  ASSERT_TRUE(activate());

  // The controller raises axis_enable before the supervisor ever saw it low.
  Peer::axis_enable(*sys_) = 1.0;
  ASSERT_TRUE(settle());
  const size_t mark = mock_->written_count();
  run_for(200ms);
  EXPECT_TRUE(no_enable_since(mark)) << "R-12: enable accepted without a falling edge";

  ASSERT_TRUE(enable_motion()) << "Enable not honoured after falling + rising edge";
}

// ───────────────────────── R-04: E-Stop on a degraded link ─────────────────────────

TEST_F(SupervisorTest, EstopIsForwardedOnDegradedLinkAndOtherRequestsAreDropped)
{
  ASSERT_TRUE(setup(base_params()));
  ASSERT_TRUE(activate());
  ASSERT_TRUE(settle());
  ASSERT_TRUE(enable_motion());

  // The PLC heartbeat freezes; the transport itself keeps working.
  mock_->set_freeze_heartbeat(true);
  ASSERT_TRUE(wait_cycles([&] {return Peer::comm_ok(*sys_) == 0.0;}, 1500ms));
  EXPECT_EQ(Peer::plc_state(*sys_), kStateUnknown);
  EXPECT_EQ(Peer::plc_estop(*sys_), 1.0) << "a lost link must look like an E-Stop to consumers";

  // 1. The enable request is dropped while axis_enable is still held high.
  const size_t mark = mock_->written_count();
  run_for(150ms);
  EXPECT_TRUE(no_enable_since(mark)) << "Enable leaked while the link is degraded";
  EXPECT_TRUE(last_is(is_safe));

  // 2. An operator E-Stop is still delivered.
  Peer::estop(*sys_) = 1.0;
  ASSERT_TRUE(wait_cycles([&] {return last_is(is_estop);}, 1000ms)) << "E-Stop not forwarded";

  // 3. It stays latched after the operator releases the button.
  Peer::estop(*sys_) = 0.0;
  run_for(150ms);
  EXPECT_TRUE(last_is(is_estop)) << "E-Stop latch dropped on a degraded link";
}

TEST_F(SupervisorTest, LinkRecoveryDoesNotResumeEnableWithoutFallingEdge)
{
  ASSERT_TRUE(setup(base_params()));
  ASSERT_TRUE(activate());
  ASSERT_TRUE(settle());
  ASSERT_TRUE(enable_motion());

  mock_->set_freeze_heartbeat(true);
  ASSERT_TRUE(wait_cycles([&] {return Peer::comm_ok(*sys_) == 0.0;}, 1500ms));

  mock_->set_freeze_heartbeat(false);
  ASSERT_TRUE(settle());
  const size_t mark = mock_->written_count();
  run_for(200ms);  // axis_enable is still held high
  EXPECT_TRUE(no_enable_since(mark)) << "R-12: Enable resumed after link loss without a falling edge";

  ASSERT_TRUE(enable_motion());
}

// ───────────────────────── R-12: latched PLC states ─────────────────────────

class FallingEdgeAfterPlcStateTest : public SupervisorTest
{
protected:
  void run(PlcState bad)
  {
    ASSERT_TRUE(setup(base_params()));
    mock_->set_plc_state(PlcState::Running);
    ASSERT_TRUE(activate());
    ASSERT_TRUE(settle());
    ASSERT_TRUE(enable_motion());

    // The PLC leaves the healthy state: the request must drop to Idle.
    mock_->set_plc_state(bad);
    ASSERT_TRUE(wait_cycles([&] {
        return Peer::plc_state(*sys_) == static_cast<double>(static_cast<uint16_t>(bad));
      }));
    ASSERT_TRUE(wait_cycles([&] {return last_is(is_valid_idle);})) << "Enable not withdrawn";

    // The PLC recovers while axis_enable is still held high: no automatic resume.
    mock_->set_plc_state(PlcState::Ready);
    ASSERT_TRUE(wait_cycles([&] {
        return Peer::plc_state(*sys_) == static_cast<double>(static_cast<uint16_t>(PlcState::Ready));
      }));
    const size_t mark = mock_->written_count();
    run_for(200ms);
    EXPECT_TRUE(no_enable_since(mark)) << "Enable resumed without a falling edge on axis_enable";

    // Falling edge, then a new rising edge: Enable is honoured again.
    ASSERT_TRUE(enable_motion());
  }
};

TEST_F(FallingEdgeAfterPlcStateTest, AfterFault) {ASSERT_NO_FATAL_FAILURE(run(PlcState::Fault));}
TEST_F(FallingEdgeAfterPlcStateTest, AfterEstop) {ASSERT_NO_FATAL_FAILURE(run(PlcState::Estop));}
TEST_F(FallingEdgeAfterPlcStateTest, AfterLost) {ASSERT_NO_FATAL_FAILURE(run(PlcState::Lost));}

// ───────────────────────── Link health ─────────────────────────

TEST_F(SupervisorTest, DeadRtThreadIsReportedAsCommLossEvenWithAFreshSnapshot)
{
  ASSERT_TRUE(setup(base_params()));
  ASSERT_TRUE(activate());
  ASSERT_TRUE(settle());

  // Stop the executor. Its last snapshot is untouched, so on its own it still
  // says "valid and fresh": only the RT pulse can reveal that nobody updates it.
  Peer::rt(*sys_).stop();
  const auto snap = Peer::rt(*sys_).read_state();
  ASSERT_TRUE(snap.valid && snap.hb_fresh) << "precondition: the stale snapshot must look healthy";

  cycle();
  EXPECT_EQ(Peer::rt_alive(*sys_), 0.0);
  EXPECT_EQ(Peer::comm_ok(*sys_), 0.0);
  EXPECT_EQ(Peer::plc_state(*sys_), kStateUnknown);
  EXPECT_EQ(Peer::plc_estop(*sys_), 1.0);
}

TEST_F(SupervisorTest, ReadReturnsErrorOnlyAfterCommLossTolerance)
{
  auto p = base_params();
  p["comm_loss_tolerance_s"] = "0.2";
  ASSERT_TRUE(setup(p));
  ASSERT_TRUE(activate());
  ASSERT_TRUE(settle());

  const auto t0 = std::chrono::steady_clock::now();
  mock_->set_freeze_heartbeat(true);

  bool got_error = false;
  const auto deadline = t0 + 3s;
  while (std::chrono::steady_clock::now() < deadline) {
    if (cycle() == hardware_interface::return_type::ERROR) {
      got_error = true;
      break;
    }
    std::this_thread::sleep_for(5ms);
  }
  const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();

  ASSERT_TRUE(got_error) << "no hardware ERROR after sustained link loss";
  EXPECT_EQ(Peer::comm_ok(*sys_), 0.0);
  // Detection (~0.1 s heartbeat timeout) plus the 0.2 s tolerance.
  EXPECT_GE(elapsed, 0.25) << "ERROR raised before the tolerance elapsed";
}

TEST_F(SupervisorTest, ReadNeverReturnsErrorWhenFailOnCommLossIsDisabled)
{
  auto p = base_params();
  p["fail_on_comm_loss"] = "false";
  p["comm_loss_tolerance_s"] = "0.1";
  ASSERT_TRUE(setup(p));
  ASSERT_TRUE(activate());
  ASSERT_TRUE(settle());

  mock_->set_freeze_heartbeat(true);
  const auto end = std::chrono::steady_clock::now() + 700ms;
  while (std::chrono::steady_clock::now() < end) {
    EXPECT_NE(cycle(), hardware_interface::return_type::ERROR);
    std::this_thread::sleep_for(5ms);
  }
  EXPECT_EQ(Peer::comm_ok(*sys_), 0.0);
}

// ───────────────────────── Request state machine ─────────────────────────

TEST_F(SupervisorTest, ResetIsRequestedInFaultAndLatchesUntilPlcRecovers)
{
  ASSERT_TRUE(setup(base_params()));
  ASSERT_TRUE(activate());
  ASSERT_TRUE(settle());

  mock_->set_plc_state(PlcState::Fault);
  ASSERT_TRUE(wait_cycles([&] {
      return Peer::plc_state(*sys_) == static_cast<double>(static_cast<uint16_t>(PlcState::Fault));
    }));

  Peer::reset(*sys_) = 1.0;
  ASSERT_TRUE(wait_cycles([&] {
      return last_is([](const ProposalMsg & p) {
          return p.state_request == static_cast<uint16_t>(StateRequest::Reset) && !is_enable(p);
        });
    })) << "Reset request never reached the PLC";

  // The operator releases reset; the request stays until the PLC leaves FAULT.
  Peer::reset(*sys_) = 0.0;
  run_for(100ms);
  EXPECT_TRUE(last_is([](const ProposalMsg & p) {
      return p.state_request == static_cast<uint16_t>(StateRequest::Reset);
    })) << "Reset request dropped before the PLC recovered";

  mock_->set_plc_state(PlcState::Ready);
  EXPECT_TRUE(wait_cycles([&] {
      return last_is([](const ProposalMsg & p) {
          return is_valid_idle(p) && p.state_request == static_cast<uint16_t>(StateRequest::Idle);
        });
    })) << "request did not return to Idle after recovery";
}

TEST_F(SupervisorTest, ResetIsIgnoredWhenPlcIsReady)
{
  ASSERT_TRUE(setup(base_params()));
  ASSERT_TRUE(activate());
  ASSERT_TRUE(settle());

  Peer::reset(*sys_) = 1.0;
  const size_t mark = mock_->written_count();
  run_for(200ms);

  const auto frames = mock_->written_since(mark);
  ASSERT_FALSE(frames.empty());
  for (const auto & w : frames) {
    ProposalMsg p;
    ASSERT_TRUE(decode_frame(w, p));
    EXPECT_NE(p.state_request, static_cast<uint16_t>(StateRequest::Reset)) << "Reset sent while READY";
  }
}

TEST_F(SupervisorTest, EnableIsNotRequestedWhilePlcIsBooting)
{
  ASSERT_TRUE(setup(base_params()));
  mock_->set_plc_state(PlcState::Boot);
  ASSERT_TRUE(activate());
  ASSERT_TRUE(settle());

  Peer::axis_enable(*sys_) = 0.0;
  run_for(50ms);
  Peer::axis_enable(*sys_) = 1.0;
  const size_t mark = mock_->written_count();
  run_for(300ms);
  EXPECT_TRUE(no_enable_since(mark)) << "Enable requested in an invalid PLC state";
}

TEST_F(SupervisorTest, EstopOnHealthyLinkLatchesAndClearsOnlyThroughReset)
{
  ASSERT_TRUE(setup(base_params()));
  ASSERT_TRUE(activate());
  ASSERT_TRUE(settle());
  ASSERT_TRUE(enable_motion());

  // 1. E-Stop pressed: delivered, Enable gone. The mock PLC is put into ESTOP.
  Peer::estop(*sys_) = 1.0;
  ASSERT_TRUE(wait_cycles([&] {return last_is(is_estop);})) << "E-Stop not delivered";
  mock_->set_plc_state(PlcState::Estop);
  mock_->set_plc_flags(static_cast<uint8_t>(PlcFlagEstopActive));

  // 2. Releasing the button does not clear the request.
  Peer::estop(*sys_) = 0.0;
  run_for(150ms);
  EXPECT_TRUE(last_is(is_estop)) << "E-Stop request cleared by releasing the button";

  // 3. Reset is requested while the PLC reports ESTOP.
  Peer::reset(*sys_) = 1.0;
  ASSERT_TRUE(wait_cycles([&] {
      return last_is([](const ProposalMsg & p) {
          return p.state_request == static_cast<uint16_t>(StateRequest::Reset) && !is_enable(p);
        });
    })) << "Reset not requested";

  // 4. The PLC recovers: the request returns to Idle and no E-Stop is left over.
  mock_->set_plc_state(PlcState::Ready);
  mock_->set_plc_flags(static_cast<uint8_t>(PlcFlagAxisEnable));
  Peer::reset(*sys_) = 0.0;
  ASSERT_TRUE(wait_cycles([&] {
      return last_is([](const ProposalMsg & p) {
          return is_valid_idle(p) && p.state_request == static_cast<uint16_t>(StateRequest::Idle);
        });
    })) << "request did not settle to Idle";

  // 5. Enable still needs a fresh falling + rising edge (axis_enable was held high).
  const size_t mark = mock_->written_count();
  run_for(150ms);
  EXPECT_TRUE(no_enable_since(mark));
  ASSERT_TRUE(enable_motion());
}

TEST_F(SupervisorTest, NonFiniteCommandProducesSafeProposal)
{
  ASSERT_TRUE(setup(base_params()));
  ASSERT_TRUE(activate());
  ASSERT_TRUE(settle());
  ASSERT_TRUE(enable_motion());

  Peer::commands(*sys_)[2] = std::numeric_limits<double>::quiet_NaN();
  const size_t mark = mock_->written_count();
  ASSERT_TRUE(wait_cycles([&] {return last_is(is_safe);})) << "NaN command not turned into a safe proposal";
  run_for(100ms);
  EXPECT_TRUE(no_enable_since(mark + 5)) << "Enable sent with a NaN command";
}

TEST_F(SupervisorTest, ProposalIdChangesOnlyWhenTheCommandChanges)
{
  ASSERT_TRUE(setup(base_params()));
  ASSERT_TRUE(activate());
  ASSERT_TRUE(settle());
  run_for(100ms);

  uint32_t id0 = 0;
  {
    ProposalMsg p;
    ASSERT_TRUE(mock_->last_proposal(p));
    id0 = p.proposal_id;
  }

  // Jitter far below the 0.001 deg threshold: same proposal.
  Peer::commands(*sys_)[0] += 1e-6;
  run_for(100ms);
  EXPECT_TRUE(last_is([&](const ProposalMsg & p) {return p.proposal_id == id0;}))
    << "sub-threshold jitter created a new proposal";

  // A real change (~0.57 deg): exactly one new id, then stable.
  Peer::commands(*sys_)[0] += 0.01;
  ASSERT_TRUE(wait_cycles([&] {
      return last_is([&](const ProposalMsg & p) {return p.proposal_id == id0 + 1;});
    })) << "a real command change did not create a new proposal";
  run_for(100ms);
  EXPECT_TRUE(last_is([&](const ProposalMsg & p) {return p.proposal_id == id0 + 1;}))
    << "proposal_id kept growing with an unchanged command";
}

}  // namespace
}  // namespace robot_supervised_control