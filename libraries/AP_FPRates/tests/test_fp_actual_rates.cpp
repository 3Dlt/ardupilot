/*
  Host tests for the Betaflight "Actual" rate curve (AP_FPRates_Math.h).
 */
#include <AP_gtest.h>

#include <AP_FPRates/AP_FPRates_Math.h>

#include <math.h>

static float bf_reference(float x, float rc_rate, float rate, float rc_expo)
{
    // Betaflight applyActualRates() with BF-stored units:
    // rcRates and rates in 10 deg/s, rcExpo in 1/100.
    // Source: betaflight src/main/fc/rc.c lines 226-236 (commit c1c901d):
    //   expof = rcExpo / 100
    //   expof = |x| * (power5(x) * expof + x * (1 - expof))
    //   centerSensitivity = rcRates * 10
    //   stickMovement = MAX(0, rates * 10 - centerSensitivity)
    //   angleRate = x * centerSensitivity + stickMovement * expof
    // The rate_limit clamp (rc.c line 681) is not applied here; the
    // tests below only use values well inside +/-1998 deg/s.
    const float x_abs = x < 0 ? -x : x;
    float expof = rc_expo / 100.0f;
    expof = x_abs * (x * x * x * x * x * expof + x * (1 - expof));
    const float center = rc_rate * 10.0f;
    float stick_movement = rate * 10.0f - center;
    if (stick_movement < 0) {
        stick_movement = 0;
    }
    return x * center + stick_movement * expof;
}

TEST(FPActualRates, ZeroInputIsZero)
{
    EXPECT_FLOAT_EQ(0.0f, fp_actual_rate_dps(0.0f, 70, 670, 0.54f));
    EXPECT_FLOAT_EQ(0.0f, fp_actual_rate_dps(0.0f, 200, 1000, 0.0f));
}

TEST(FPActualRates, FullStickIsMaxRate)
{
    EXPECT_NEAR(670.0f, fp_actual_rate_dps(1.0f, 70, 670, 0.54f), 1e-3);
    EXPECT_NEAR(-670.0f, fp_actual_rate_dps(-1.0f, 70, 670, 0.54f), 1e-3);
    EXPECT_NEAR(1000.0f, fp_actual_rate_dps(1.0f, 200, 1000, 0.0f), 1e-3);
    EXPECT_NEAR(1000.0f, fp_actual_rate_dps(1.0f, 200, 1000, 1.0f), 1e-3);
}

TEST(FPActualRates, CenterSlopeIsCenterSensitivity)
{
    const float h = 1e-3f;
    for (float e : {0.0f, 0.54f, 0.9f}) {
        const float slope = (fp_actual_rate_dps(h, 70, 670, e) - fp_actual_rate_dps(-h, 70, 670, e)) / (2 * h);
        EXPECT_NEAR(70.0f, slope, 1.0f) << "expo " << e;
    }
}

TEST(FPActualRates, OddSymmetry)
{
    for (float x = 0.0f; x <= 1.0f; x += 0.05f) {
        EXPECT_FLOAT_EQ(-fp_actual_rate_dps(x, 70, 670, 0.54f), fp_actual_rate_dps(-x, 70, 670, 0.54f));
    }
}

TEST(FPActualRates, ClampBeyondFullStick)
{
    EXPECT_FLOAT_EQ(fp_actual_rate_dps(1.0f, 70, 670, 0.54f), fp_actual_rate_dps(1.7f, 70, 670, 0.54f));
    EXPECT_FLOAT_EQ(fp_actual_rate_dps(-1.0f, 70, 670, 0.54f), fp_actual_rate_dps(-3.0f, 70, 670, 0.54f));
    EXPECT_FLOAT_EQ(0.0f, fp_actual_rate_dps(NAN, 70, 670, 0.54f));
}

TEST(FPActualRates, ExpoZeroIsLinearWhenCenterEqualsMax)
{
    // with expo 0 and no stick movement band the curve is exactly linear
    for (float x = -1.0f; x <= 1.0f; x += 0.1f) {
        EXPECT_NEAR(500.0f * x, fp_actual_rate_dps(x, 500, 500, 0.0f), 1e-3);
    }
    // max below center: stick movement clamps to 0, linear with center slope
    EXPECT_NEAR(150.0f, fp_actual_rate_dps(0.5f, 300, 100, 0.0f), 1e-3);
}

TEST(FPActualRates, ExpoZeroIsQuadraticAddOn)
{
    // expo 0: rate = c*x + (m-c)*x*|x|
    for (float x = -1.0f; x <= 1.0f; x += 0.1f) {
        const float ax = x < 0 ? -x : x;
        EXPECT_NEAR(70.0f * x + 600.0f * x * ax, fp_actual_rate_dps(x, 70, 670, 0.0f), 1e-3);
    }
}

TEST(FPActualRates, MonotonicIncreasing)
{
    float prev = fp_actual_rate_dps(-1.0f, 70, 670, 0.54f);
    for (float x = -0.99f; x <= 1.0f; x += 0.01f) {
        const float r = fp_actual_rate_dps(x, 70, 670, 0.54f);
        EXPECT_GE(r, prev);
        prev = r;
    }
}

TEST(FPActualRates, MatchesBetaflightReference)
{
    // BF units: rcRates 7, rates 67, rcExpo 54
    for (float x = -1.0f; x <= 1.0f; x += 0.01f) {
        EXPECT_NEAR(bf_reference(x, 7, 67, 54), fp_actual_rate_dps(x, 70, 670, 0.54f), 1e-3);
        EXPECT_NEAR(bf_reference(x, 20, 80, 30), fp_actual_rate_dps(x, 200, 800, 0.30f), 1e-3);
    }
}

TEST(FPActualRates, NegativeCenterAndMaxClampToZero)
{
    // negative center: treated as 0, curve is pure stick movement band
    EXPECT_NEAR(670.0f, fp_actual_rate_dps(1.0f, -100, 670, 0.0f), 1e-3);
    EXPECT_NEAR(0.0f, fp_actual_rate_dps(0.0f, -100, 670, 0.0f), 1e-6);
    // negative max with positive center: linear with center slope
    EXPECT_NEAR(35.0f, fp_actual_rate_dps(0.5f, 70, -500, 0.0f), 1e-3);
    // both negative: zero rate, never a reversed rate
    for (float x = -1.0f; x <= 1.0f; x += 0.1f) {
        EXPECT_FLOAT_EQ(0.0f, fp_actual_rate_dps(x, -70, -670, 0.5f));
    }
}

TEST(FPActualRates, ExpoOutOfRangeClamps)
{
    EXPECT_FLOAT_EQ(fp_actual_rate_dps(0.5f, 70, 670, 0.0f), fp_actual_rate_dps(0.5f, 70, 670, -2.0f));
    EXPECT_FLOAT_EQ(fp_actual_rate_dps(0.5f, 70, 670, 1.0f), fp_actual_rate_dps(0.5f, 70, 670, 5.0f));
}

TEST(FPActualRates, NonFiniteParamsAreSafe)
{
    // NaN / Inf expo behaves as expo 0
    for (float x = -1.0f; x <= 1.0f; x += 0.1f) {
        const float ref = fp_actual_rate_dps(x, 70, 670, 0.0f);
        EXPECT_FLOAT_EQ(ref, fp_actual_rate_dps(x, 70, 670, NAN));
        EXPECT_FLOAT_EQ(ref, fp_actual_rate_dps(x, 70, 670, INFINITY));
        EXPECT_FLOAT_EQ(ref, fp_actual_rate_dps(x, 70, 670, -INFINITY));
    }
    // NaN / Inf center or max fall back to the Betaflight defaults 70 / 670
    for (float x = -1.0f; x <= 1.0f; x += 0.1f) {
        const float ref = fp_actual_rate_dps(x, 70, 670, 0.3f);
        EXPECT_FLOAT_EQ(ref, fp_actual_rate_dps(x, NAN, 670, 0.3f));
        EXPECT_FLOAT_EQ(ref, fp_actual_rate_dps(x, 70, NAN, 0.3f));
        EXPECT_FLOAT_EQ(ref, fp_actual_rate_dps(x, INFINITY, -INFINITY, 0.3f));
    }
    // output is always finite
    for (float x = -1.0f; x <= 1.0f; x += 0.05f) {
        EXPECT_TRUE(isfinite(fp_actual_rate_dps(x, NAN, NAN, NAN)));
    }
}

TEST(FPActualRates, HugeValuesAreLimited)
{
    // params clamp to 2000 deg/s, output clamps to +/-1998 like Betaflight
    EXPECT_FLOAT_EQ(1998.0f, fp_actual_rate_dps(1.0f, 70, 1e9f, 0.5f));
    EXPECT_FLOAT_EQ(-1998.0f, fp_actual_rate_dps(-1.0f, 70, 1e9f, 0.5f));
    EXPECT_FLOAT_EQ(1998.0f, fp_actual_rate_dps(1.0f, 1e30f, 1e30f, 0.0f));
    EXPECT_FLOAT_EQ(-1998.0f, fp_actual_rate_dps(-1.0f, 3.4e38f, 0, 0.0f));
    // center clamped to 2000 gives slope 2000 near zero stick
    EXPECT_NEAR(200.0f, fp_actual_rate_dps(0.1f, 1e6f, 0, 0.0f), 1e-2);
    for (float x = -1.0f; x <= 1.0f; x += 0.05f) {
        const float r = fp_actual_rate_dps(x, 1e20f, 1e20f, 0.7f);
        EXPECT_LE(r, 1998.0f);
        EXPECT_GE(r, -1998.0f);
    }
}

AP_GTEST_MAIN()
