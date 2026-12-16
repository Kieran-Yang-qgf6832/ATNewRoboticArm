#include <gtest/gtest.h>

#include <string>

#include <yaml-cpp/yaml.h>

#include "task_manager/payload_types.hpp"

TEST(PayloadTypes, ParsesValidPayloadWithDefaults) {
    const YAML::Node node = YAML::Load("{mass: 0.3, size: [0.35, 0.35, 0.35]}");
    PayloadSpec payload;
    std::string error;
    ASSERT_TRUE(parse_payload_yaml(node, "payload", &payload, &error)) << error;
    EXPECT_TRUE(payload.valid);
    EXPECT_DOUBLE_EQ(payload.mass, 0.3);
    EXPECT_DOUBLE_EQ(payload.size[0], 0.35);
    EXPECT_DOUBLE_EQ(payload.offset[0], 0.0);
    EXPECT_DOUBLE_EQ(payload.yaw, 0.0);
}

TEST(PayloadTypes, ParsesOffsetAndYaw) {
    const YAML::Node node = YAML::Load("{mass: 0.2, size: [0.2, 0.2, 0.1], offset: [0.0, 0.0, -0.14], yaw: 0.5}");
    PayloadSpec payload;
    std::string error;
    ASSERT_TRUE(parse_payload_yaml(node, "payload", &payload, &error)) << error;
    EXPECT_DOUBLE_EQ(payload.offset[2], -0.14);
    EXPECT_DOUBLE_EQ(payload.yaw, 0.5);
}

TEST(PayloadTypes, RejectsMissingMass) {
    const YAML::Node node = YAML::Load("{size: [0.35, 0.35, 0.35]}");
    PayloadSpec payload;
    std::string error;
    EXPECT_FALSE(parse_payload_yaml(node, "payload", &payload, &error));
    EXPECT_NE(error.find("mass"), std::string::npos);
}

TEST(PayloadTypes, RejectsOutOfRangeValues) {
    for (const std::string text : {
             "{mass: 3.0, size: [0.35, 0.35, 0.35]}",
             "{mass: 0.3, size: [0.0, 0.35, 0.35]}",
             "{mass: 0.3, size: [0.35, 0.35, 0.35], offset: [0.6, 0.0, 0.0]}",
             "{mass: 0.3, size: [0.35, 0.35, 0.35], yaw: .nan}",
         }) {
        const YAML::Node node = YAML::Load(text);
        PayloadSpec payload;
        std::string error;
        EXPECT_FALSE(parse_payload_yaml(node, "payload", &payload, &error)) << text;
        EXPECT_FALSE(error.empty());
    }
}

TEST(PayloadTypes, RejectsUnknownField) {
    const YAML::Node node = YAML::Load("{mass: 0.3, size: [0.35, 0.35, 0.35], foo: 1}");
    PayloadSpec payload;
    std::string error;
    EXPECT_FALSE(parse_payload_yaml(node, "payload", &payload, &error));
    EXPECT_NE(error.find("foo"), std::string::npos);
}