#include "TestFramework.h"

#include <cmath>
#include <cstdio>

#include "sim/Constants.h"
#include "sim/Diagnostics.h"
#include "sim/GravitySystem.h"
#include "sim/OrbitMath.h"

using namespace sim;

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadiansToArcsec = 180.0 / kPi * 3600.0;

// Mercury, from the NASA fact sheet.
constexpr double kMercurySemiMajorAxis = 5.790905e10;  // m
constexpr double kMercuryEccentricity = 0.205630;
constexpr double kMercuryMass = 3.3011e23;

// Sun plus one planet, started at perihelion on the +X axis so the initial
// periapsis direction is exactly zero and any rotation is the effect measured.
GravitySystem makeTwoBody(double semiMajorAxis, double eccentricity,
                          double planetMass, bool relativistic) {
    GravitySystem system;
    system.settings().stabilization = Stabilization::None;
    system.settings().trailLength = 0;
    system.settings().relativisticCorrection = relativistic;

    CelestialBody sun;
    sun.name = "Sun";
    sun.mass = constants::kSolarMass;
    sun.radius = 6.9634e8;
    sun.fixed = true;  // removes the barycentre wobble from the measurement
    sun.showTrail = false;
    system.add(sun);

    CelestialBody planet;
    planet.name = "Planet";
    planet.mass = planetMass;
    planet.radius = 2.4e6;
    planet.showTrail = false;
    planet.position = Vec3(perihelionDistance(semiMajorAxis, eccentricity), 0.0, 0.0);
    planet.velocity =
        progradeTangent(0.0) *
        perihelionSpeed(constants::kSolarMass, semiMajorAxis, eccentricity);
    system.add(planet);
    return system;
}

// Integrates for `seconds` and returns the total rotation of the periapsis
// direction, unwrapped so it accumulates past a full turn rather than folding
// back into [-pi, pi].
//
// The result is signed IN THE DIRECTION OF MOTION -- positive means the
// periapsis advances -- rather than in the direction of increasing phase angle.
// Those differ by a sign for a prograde orbit, and tying the measurement to the
// orbit's own sense means the answer does not change if the scene is laid out
// the other way round.
double measurePrecession(GravitySystem& system, double seconds, double dt) {
    const double mu = constants::kG * constants::kSolarMass;

    auto currentAngle = [&]() {
        const CelestialBody& sun = system.bodies()[0];
        const CelestialBody& planet = system.bodies()[1];
        return periapsisAngle(planet.position - sun.position,
                              planet.velocity - sun.velocity, mu);
    };

    const CelestialBody& sun = system.bodies()[0];
    const CelestialBody& planet = system.bodies()[1];
    // Phase angle runs the opposite way to a prograde orbit, hence the minus.
    const double sense = -orbitSense(planet.position - sun.position,
                                     planet.velocity - sun.velocity);

    double previous = currentAngle();
    double accumulated = 0.0;
    const long long steps = static_cast<long long>(seconds / dt);

    for (long long i = 0; i < steps; ++i) {
        system.step(dt);
        const double angle = currentAngle();
        double delta = angle - previous;
        // Unwrap: a jump larger than half a turn is the atan2 branch cut, not
        // real motion.
        if (delta > kPi) delta -= 2.0 * kPi;
        if (delta < -kPi) delta += 2.0 * kPi;
        accumulated += delta;
        previous = angle;
    }
    return accumulated * sense;
}

}  // namespace

TEST(relativity_perihelion_formula_gives_43_arcsec_for_mercury) {
    // The closed form first, so a failure in the simulation can be told apart
    // from a failure in the number it is being compared against.
    const double perOrbit = relativisticPerihelionAdvance(
        constants::kSolarMass, kMercurySemiMajorAxis, kMercuryEccentricity);
    const double period = orbitalPeriod(constants::kSolarMass, kMercurySemiMajorAxis);
    const double orbitsPerCentury = 100.0 * constants::kJulianYear / period;
    const double arcsecPerCentury = perOrbit * orbitsPerCentury * kRadiansToArcsec;

    CHECK_NEAR(period / constants::kDay, 87.969, 0.05);  // Mercury's year
    CHECK_NEAR(arcsecPerCentury, 43.0, 0.5);
}

TEST(relativity_newtonian_precession_is_numerical_and_scales_as_dt_squared) {
    // The control, and the reason the headline measurement below is done by
    // differencing rather than directly.
    //
    // A Kepler ellipse is closed, so a Newtonian two-body orbit should show no
    // precession at all. It does: velocity Verlet conserves a shadow
    // Hamiltonian whose orbit precesses, and at a 600 s step on Mercury's
    // eccentricity that artificial drift is about -38 arcsec/century --
    // comparable in size to the 43 the relativistic term produces, and
    // retrograde where the real effect is prograde.
    //
    // That is truncation error rather than a bug, and the way to show it is to
    // refine the step: a second-order method's error should fall by roughly
    // four for each halving.
    auto driftArcsecPerCentury = [](double dt, double years) {
        GravitySystem system = makeTwoBody(kMercurySemiMajorAxis, kMercuryEccentricity,
                                           kMercuryMass, /*relativistic=*/false);
        const double drift = measurePrecession(system, years * constants::kJulianYear, dt);
        return drift * kRadiansToArcsec * (100.0 / years);
    };

    const double years = 4.0;
    const double coarse = driftArcsecPerCentury(1200.0, years);
    const double medium = driftArcsecPerCentury(600.0, years);
    const double fine = driftArcsecPerCentury(300.0, years);

    std::printf("         Newtonian numerical drift: %+.2f (dt=1200 s), "
                "%+.2f (600 s), %+.2f (300 s) arcsec/century\n",
                coarse, medium, fine);

    // Monotonically towards zero, and roughly a factor of four per halving.
    CHECK_LESS(std::abs(medium), std::abs(coarse));
    CHECK_LESS(std::abs(fine), std::abs(medium));
    const double ratio = std::abs(coarse) / std::abs(fine);
    CHECK(ratio > 6.0);   // two halvings of a second-order method: about 16x
    CHECK(ratio < 40.0);
}

TEST(relativity_reproduces_mercurys_perihelion_precession) {
    // The headline check: switch the 1PN term on and measure the advance
    // numerically. This is the classic test of general relativity, and getting
    // 43 arcsec per century out of an integrator is a strong signal that both
    // the correction and the integration are right.
    //
    // The run covers a whole number of orbits. The osculating perihelion also
    // wobbles within each orbit, so stopping part-way round (20 years is 83.04
    // orbits) leaves some of that wobble in the answer: 0.2 arcsec too low.
    const double period = orbitalPeriod(constants::kSolarMass, kMercurySemiMajorAxis);
    const double orbits = 83.0;
    const double centuries = orbits * period / (100.0 * constants::kJulianYear);

    GravitySystem newtonian = makeTwoBody(kMercurySemiMajorAxis, kMercuryEccentricity,
                                          kMercuryMass, false);
    GravitySystem relativistic = makeTwoBody(kMercurySemiMajorAxis, kMercuryEccentricity,
                                             kMercuryMass, true);

    const double dt = period / 12000.0;  // about 633 s
    const double seconds = (orbits * 12000.0 + 0.5) * dt;  // exactly 996 000 steps
    const double baseline = measurePrecession(newtonian, seconds, dt);
    const double withCorrection = measurePrecession(relativistic, seconds, dt);

    // Subtracting the Newtonian run removes whatever numerical drift the
    // integrator contributes, leaving the physical effect.
    const double measured = (withCorrection - baseline) * kRadiansToArcsec / centuries;
    const double expected =
        relativisticPerihelionAdvance(constants::kSolarMass, kMercurySemiMajorAxis,
                                      kMercuryEccentricity) *
        orbits * kRadiansToArcsec / centuries;

    std::printf("         Mercury precession: measured %.3f, expected %.3f "
                "arcsec/century\n", measured, expected);

    CHECK(measured > 0.0);  // prograde, as observed
    CHECK_NEAR(measured, expected, 0.01);
    CHECK_NEAR(measured, 42.98, 0.02);  // the textbook value
}

TEST(relativity_precession_measurement_does_not_depend_on_the_orbit_direction) {
    // Reflecting the whole system through the XY plane turns a prograde orbit
    // retrograde. That is a mirror image, not different physics, so the
    // perihelion must still advance by the same amount. If the answer flipped
    // sign, the 43 arcsec above would be an artefact of which way round the
    // scene happened to be laid out.
    auto advance = [](bool mirrored) {
        auto build = [&](bool relativistic) {
            GravitySystem system = makeTwoBody(kMercurySemiMajorAxis, kMercuryEccentricity,
                                               kMercuryMass, relativistic);
            if (mirrored) {
                for (CelestialBody& body : system.bodies()) {
                    body.position.z = -body.position.z;
                    body.velocity.z = -body.velocity.z;
                }
            }
            return system;
        };
        GravitySystem newtonian = build(false);
        GravitySystem relativistic = build(true);
        const double years = 4.0;
        const double seconds = years * constants::kJulianYear;
        const double difference = measurePrecession(relativistic, seconds, 600.0) -
                                  measurePrecession(newtonian, seconds, 600.0);
        return difference * kRadiansToArcsec * (100.0 / years);
    };

    const double prograde = advance(false);
    const double retrograde = advance(true);
    std::printf("         Advance measured prograde %+.2f, mirrored %+.2f "
                "arcsec/century\n", prograde, retrograde);

    CHECK(prograde > 0.0);
    CHECK(retrograde > 0.0);
    CHECK_REL(retrograde, prograde, 1e-9);
}

TEST(relativity_advance_scales_as_the_closed_form_predicts) {
    // 6 pi G M / (c^2 a (1 - e^2)) says the advance per orbit falls with
    // semi-major axis. Measuring two different orbits and comparing the ratio
    // tests the correction's shape, not just one number.
    auto advancePerOrbit = [](double semiMajorAxis, double eccentricity) {
        GravitySystem newtonian =
            makeTwoBody(semiMajorAxis, eccentricity, 1.0e20, false);
        GravitySystem relativistic =
            makeTwoBody(semiMajorAxis, eccentricity, 1.0e20, true);

        const double period = orbitalPeriod(constants::kSolarMass, semiMajorAxis);
        const double seconds = 30.0 * period;
        const double dt = period / 20000.0;
        const double difference = measurePrecession(relativistic, seconds, dt) -
                                  measurePrecession(newtonian, seconds, dt);
        return difference / 30.0;
    };

    const double inner = advancePerOrbit(kMercurySemiMajorAxis, kMercuryEccentricity);
    const double outer = advancePerOrbit(2.0 * kMercurySemiMajorAxis, kMercuryEccentricity);

    const double predictedInner = relativisticPerihelionAdvance(
        constants::kSolarMass, kMercurySemiMajorAxis, kMercuryEccentricity);
    const double predictedOuter = relativisticPerihelionAdvance(
        constants::kSolarMass, 2.0 * kMercurySemiMajorAxis, kMercuryEccentricity);

    CHECK_REL(inner, predictedInner, 0.05);
    CHECK_REL(outer, predictedOuter, 0.05);
    // Doubling a halves the advance per orbit.
    CHECK_NEAR(inner / outer, 2.0, 0.15);
}

TEST(relativity_correction_is_negligible_at_solar_system_scale) {
    // It must not quietly change ordinary results. Over a decade of Earth's
    // orbit the correction should move nothing measurable.
    auto earthRadiusAfterDecade = [](bool relativistic) {
        GravitySystem system = makeTwoBody(constants::kAu, 0.0167,
                                           constants::kEarthMass, relativistic);
        const double dt = 3600.0;
        const long long steps =
            static_cast<long long>(10.0 * constants::kJulianYear / dt);
        for (long long i = 0; i < steps; ++i) system.step(dt);
        return glm::length(system.bodies()[1].position);
    };

    const double newtonian = earthRadiusAfterDecade(false);
    const double relativistic = earthRadiusAfterDecade(true);
    CHECK_LESS(std::abs(relativistic - newtonian) / newtonian, 1e-6);
}

TEST(relativity_is_off_by_default) {
    // The simulator is Newtonian unless explicitly told otherwise.
    GravitySystem system;
    CHECK(!system.settings().relativisticCorrection);
    CHECK(system.settings().relativisticStrength == 1.0);
}

TEST(relativity_correction_applies_under_the_barnes_hut_solver_too) {
    // The solver setting chooses how the Newtonian term is approximated. It must
    // not decide whether the 1PN term exists at all: both are independent,
    // persisted UI controls, so a user can select the tree and tick 1PN and has
    // every reason to expect the physics they asked for.
    //
    // The Barnes-Hut branch used to return before the correction was applied, so
    // this combination silently produced a purely Newtonian result.
    auto perihelionShift = [](GravitySolver solver) {
        GravitySystem system = makeTwoBody(kMercurySemiMajorAxis, kMercuryEccentricity,
                                           kMercuryMass, true);
        system.settings().solver = solver;

        // One orbit is enough: the question is whether the term is present, not
        // how accurately it accumulates over a century.
        const double period = orbitalPeriod(constants::kSolarMass, kMercurySemiMajorAxis);
        const double dt = period / 20000.0;
        for (long long i = 0; i < 20000; ++i) system.step(dt);
        return system.bodies()[1].position;
    };

    const Vec3 direct = perihelionShift(GravitySolver::Direct);
    const Vec3 tree = perihelionShift(GravitySolver::BarnesHut);

    // Two bodies means the tree opens to an exact pairwise evaluation, so the
    // Newtonian part agrees to rounding and any real difference here would be
    // the missing correction.
    const double separation = glm::length(direct - tree);
    CHECK_LESS(separation / glm::length(direct), 1e-9);

    // Guard against the test passing because neither path applies it: with the
    // correction off, the same run must land somewhere measurably different.
    GravitySystem newtonian = makeTwoBody(kMercurySemiMajorAxis, kMercuryEccentricity,
                                          kMercuryMass, false);
    newtonian.settings().solver = GravitySolver::BarnesHut;
    const double period = orbitalPeriod(constants::kSolarMass, kMercurySemiMajorAxis);
    const double dt = period / 20000.0;
    for (long long i = 0; i < 20000; ++i) newtonian.step(dt);

    const double newtonianGap = glm::length(newtonian.bodies()[1].position - tree);
    CHECK(newtonianGap > 0.0);
}
