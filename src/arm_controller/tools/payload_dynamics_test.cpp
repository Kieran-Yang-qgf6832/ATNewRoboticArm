#include <gtest/gtest.h>

#include <Eigen/Dense>
#include <string>

#include "model_from_urdf.hpp"

namespace {

const std::string kUrdf = std::string(ARM_MODEL_DIR) + "/robotic_arm_sim_pregrasp.urdf";

PayloadParams make_payload(double mass) {
    PayloadParams payload;
    payload.mass   = mass;
    payload.size   = Eigen::Vector3d(0.35, 0.35, 0.35);
    payload.offset = Eigen::Vector3d(0.0, 0.0, -0.216);
    payload.yaw    = 0.0;
    payload.valid  = true;
    return payload;
}

} // namespace

TEST(PayloadDynamics, InvalidPayloadIsZero) {
    ModelFromURDF model(kUrdf, "link6");
    const Eigen::VectorXd q   = Eigen::VectorXd::Zero(model.dof());
    const Eigen::VectorXd dq  = Eigen::VectorXd::Zero(model.dof());
    const Eigen::VectorXd ddq = Eigen::VectorXd::Zero(model.dof());
    Eigen::VectorXd tau(model.dof());
    PayloadParams payload;
    ASSERT_TRUE(model.payload_torque(q, dq, ddq, payload, &tau));
    EXPECT_TRUE(tau.isZero());
}

TEST(PayloadDynamics, ValidPayloadIsFiniteAndScalesWithMass) {
    ModelFromURDF model(kUrdf, "link6");
    const Eigen::VectorXd q   = Eigen::VectorXd::Zero(model.dof());
    const Eigen::VectorXd dq  = Eigen::VectorXd::Zero(model.dof());
    const Eigen::VectorXd ddq = Eigen::VectorXd::Zero(model.dof());

    Eigen::VectorXd tau_one(model.dof());
    Eigen::VectorXd tau_two(model.dof());
    ASSERT_TRUE(model.payload_torque(q, dq, ddq, make_payload(0.3), &tau_one));
    ASSERT_TRUE(model.payload_torque(q, dq, ddq, make_payload(0.6), &tau_two));
    EXPECT_TRUE(tau_one.allFinite());
    EXPECT_GT(tau_one.norm(), 0.0);
    EXPECT_TRUE(tau_two.isApprox(2.0 * tau_one, 1e-9));
}

TEST(PayloadDynamics, ZeroMassIsTreatedAsInvalid) {
    ModelFromURDF model(kUrdf, "link6");
    const Eigen::VectorXd q   = Eigen::VectorXd::Zero(model.dof());
    const Eigen::VectorXd dq  = Eigen::VectorXd::Zero(model.dof());
    const Eigen::VectorXd ddq = Eigen::VectorXd::Zero(model.dof());
    Eigen::VectorXd tau(model.dof());
    PayloadParams payload = make_payload(0.0);
    ASSERT_TRUE(model.payload_torque(q, dq, ddq, payload, &tau));
    EXPECT_TRUE(tau.isZero());
}