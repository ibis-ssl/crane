// Copyright (c) 2026 ibis-ssl
//
// Use of this source code is governed by an MIT-style
// license that can be found in the LICENSE file or at
// https://opensource.org/licenses/MIT.

#include <gtest/gtest.h>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <crane_session_coordinator/configuration_manager.hpp>
#include <stdexcept>

namespace crane
{
class InitialSession : public ::testing::Test
{
protected:
  ConfigurationManager config{
    ament_index_cpp::get_package_share_directory("crane_session_coordinator")};
};

TEST_F(InitialSession, EventNameIsUsedAsIs)
{
  EXPECT_EQ(config.resolveInitialSession("HALT"), "HALT");
  EXPECT_EQ(config.getSessionNameForEvent("INJECTION"), "HALT");
}

TEST_F(InitialSession, SituationNameIsTreatedAsInjection)
{
  EXPECT_EQ(config.resolveInitialSession("ROBOT_TEST"), "INJECTION");
  EXPECT_EQ(config.getSessionNameForEvent("INJECTION"), "ROBOT_TEST");
}

TEST_F(InitialSession, EmptyMeansNoInitialAssignment)
{
  EXPECT_EQ(config.resolveInitialSession(""), "");
}

TEST_F(InitialSession, UnknownNameIsRejected)
{
  EXPECT_THROW(config.resolveInitialSession("ROBOT_TSET"), std::invalid_argument);
}
}  // namespace crane
