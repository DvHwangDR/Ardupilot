#include <AP_gtest.h>
#include <AP_HAL/AP_HAL.h>
#include <AC_PID/AC_PID.h>
#include <AC_PID/AC_PID_2D.h>
#include <AC_PID/AC_PID_Basic.h>
#include <memory>

const AP_HAL::HAL& hal = AP_HAL::get_HAL();

static const AP_Param::Info var_info[] = {
    AP_VAREND
};
static AP_Param param_loader{var_info};

TEST(AC_PID_2DOF, Default1DOFCompatibility)
{
    std::unique_ptr<AC_PID> pid(new AC_PID(1.5f, 0.5f, 0.1f, 0.0f, 10.0f, 0.0f, 0.0f, 0.0f));
    EXPECT_FLOAT_EQ(pid->b_wt().get(), 1.0f);
    EXPECT_FLOAT_EQ(pid->c_wt().get(), 1.0f);

    const float dt = 0.01f;
    // First sample resets filters (D = 0)
    const float out1 = pid->update_all(1.0f, 0.0f, dt);
    EXPECT_NEAR(out1, 1.5f + 0.5f * 1.0f * dt, 1e-5f);

    // Step target again: with c_wt = 1.0, D reacts to error change
    const float out2 = pid->update_all(2.0f, 0.0f, dt);
    const float expected_p = 1.5f * 2.0f;
    const float expected_i = 0.5f * (1.0f + 2.0f) * dt;
    const float expected_d = 0.1f * ((2.0f - 1.0f) / dt);
    EXPECT_NEAR(out2, expected_p + expected_i + expected_d, 1e-4f);
}

TEST(AC_PID_2DOF, DerivativeOnMeasurementNoKick)
{
    std::unique_ptr<AC_PID> pid(new AC_PID(1.0f, 0.0f, 0.2f, 0.0f, 10.0f, 0.0f, 0.0f, 0.0f));
    pid->set_b_wt(1.0f);
    pid->set_c_wt(0.0f);

    const float dt = 0.01f;
    pid->update_all(0.0f, 0.0f, dt);

    // Step target from 0 -> 1 while measurement stays 0: D must be 0 (no derivative kick)
    const float out = pid->update_all(1.0f, 0.0f, dt);
    EXPECT_NEAR(pid->get_d(), 0.0f, 1e-6f);
    EXPECT_NEAR(out, 1.0f, 1e-6f);

    // Now measurement changes 0 -> 0.5 while target stays 1: D opposes measurement rise
    pid->update_all(1.0f, 0.5f, dt);
    EXPECT_NEAR(pid->get_d(), -0.2f * (0.5f / dt), 1e-4f);
}

TEST(AC_PID_2DOF, ProportionalSetpointWeight)
{
    std::unique_ptr<AC_PID> pid(new AC_PID(2.0f, 1.0f, 0.0f, 0.0f, 10.0f, 0.0f, 0.0f, 0.0f));
    pid->set_b_wt(0.8f);
    pid->set_c_wt(0.0f);

    const float dt = 0.01f;
    pid->update_all(1.0f, 0.0f, dt);

    // P uses b_wt * target - measurement = 0.8 * 1.0 = 0.8 -> P_out = 2.0 * 0.8 = 1.6
    // I uses full error = target - measurement = 1.0 -> I_out = 1.0 * 1.0 * 0.01 = 0.01
    EXPECT_NEAR(pid->get_p(), 1.6f, 1e-6f);
    EXPECT_NEAR(pid->get_i(), 0.01f, 1e-6f);
}

TEST(AC_PID_2D_2DOF, SetpointWeightsAndNoKick)
{
    std::unique_ptr<AC_PID_2D> pid2d(new AC_PID_2D(2.0f, 1.0f, 0.2f, 0.0f, 10.0f, 0.0f, 0.0f));
    pid2d->set_b_wt(0.8f);
    pid2d->set_c_wt(0.0f);

    const float dt = 0.01f;
    const Vector2f limit{0.0f, 0.0f};
    pid2d->update_all(Vector2f{0.0f, 0.0f}, Vector2f{0.0f, 0.0f}, dt, limit);

    const Vector2f out = pid2d->update_all(Vector2f{1.0f, -1.0f}, Vector2f{0.0f, 0.0f}, dt, limit);
    EXPECT_NEAR(pid2d->get_pid_info_x().D, 0.0f, 1e-6f);
    EXPECT_NEAR(pid2d->get_pid_info_y().D, 0.0f, 1e-6f);
    EXPECT_NEAR(out.x, 2.0f * 0.8f + 1.0f * dt, 1e-5f);
    EXPECT_NEAR(out.y, -2.0f * 0.8f - 1.0f * dt, 1e-5f);
}

TEST(AC_PID_Basic_2DOF, SetpointWeightsAndNoKick)
{
    std::unique_ptr<AC_PID_Basic> pid_basic(new AC_PID_Basic(2.0f, 1.0f, 0.2f, 0.0f, 10.0f, 0.0f, 0.0f));
    pid_basic->set_b_wt(0.8f);
    pid_basic->set_c_wt(0.0f);

    const float dt = 0.01f;
    EXPECT_FLOAT_EQ(pid_basic->update_all(0.0f, 0.0f, dt), 0.0f);

    const float out = pid_basic->update_all(1.0f, 0.0f, dt);
    EXPECT_NEAR(pid_basic->get_d(), 0.0f, 1e-6f);
    EXPECT_NEAR(pid_basic->get_p(), 1.6f, 1e-6f);
    EXPECT_NEAR(out, 1.6f + 0.01f, 1e-5f);
}

AP_GTEST_MAIN()
