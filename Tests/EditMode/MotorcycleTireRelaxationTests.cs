using System;
using NUnit.Framework;

namespace Parozu.PacejkaPhysics.Tests.EditMode
{
    /// <summary>
    /// Relajación lateral (<see cref="MotorcycleTireRelaxation"/>) frente a la solución exacta de Pacejka (2006), ec. 7.7,
    /// los datos de Sharp et al. (2004), §4.8, y los rangos de Cossalter (2006), §2.5.7 y §2.8.
    /// </summary>
    public class MotorcycleTireRelaxationTests
    {
        const float DegToRad = (float)(Math.PI / 180.0);
        const float Gravity = 9.81f;

        static readonly MotorcycleTireCoefficients Front = MotorcycleTirePresets.Front120_70;
        static readonly MotorcycleTireCoefficients Rear = MotorcycleTirePresets.Rear180_55;

        static TireInput Input(float speed, float lateralSpeed, float load, float camber = 0f)
        {
            return new TireInput
            {
                NormalLoadN = load,
                ForwardSpeedMps = speed,
                LateralSpeedMps = lateralSpeed,
                WheelAngularVelocityRadPerSec = speed / 0.3f,
                EffectiveRadiusM = 0.3f,
                CamberAngleRad = camber,
                SurfaceFriction = 1f
            };
        }

        static TireInput Slip(float speed, float slipAngleRad, float load, float camber = 0f)
            => Input(speed, -speed * MathF.Tan(slipAngleRad), load, camber);

        #region Longitud de relajación y rigidez de la carcasa

        [Test]
        public void RelaxationLength_FollowsSharpFormula()
        {
            // Sharp et al. (2004), §4.8: σf = Kyα·(8,633e−6 + 3,725e−8·V + 8,389e−10·V²), σr = Kyα·(9,694e−6 − 1,333e−8·V + 1,898e−9·V²).
            foreach (float v in new[] { 0f, 10f, 30f, 60f, 90f })
            {
                float kf = MotorcycleTireModel.CorneringStiffness(1183f, 0.2f, Front);
                float kr = MotorcycleTireModel.CorneringStiffness(1172f, 0.2f, Rear);
                float sf = kf * (8.633e-6f + 3.725e-8f * v + 8.389e-10f * v * v);
                float sr = kr * (9.694e-6f - 1.333e-8f * v + 1.898e-9f * v * v);
                Assert.That(MotorcycleTireRelaxation.LateralRelaxationLength(1183f, 0.2f, v, Front), Is.EqualTo(sf).Within(1e-5 * sf + 1e-7));
                Assert.That(MotorcycleTireRelaxation.LateralRelaxationLength(1172f, 0.2f, v, Rear), Is.EqualTo(sr).Within(1e-5 * sr + 1e-7));
            }

            // Valores de la presimulación (Docs/MotorcycleTireModel.md): delantero a 1183 N, 100 km/h → 0,199 m.
            Assert.That(MotorcycleTireRelaxation.LateralRelaxationLength(1183f, 0f, 100f / 3.6f, Front), Is.EqualTo(0.199).Within(0.001));
        }

        [Test]
        public void RelaxationLength_IsWithinCossalterRange()
        {
            // Cossalter (2006), §2.5.7: 0,12–0,45 m entre 20 km/h y 250 km/h.
            foreach (var (tire, load) in new[] { (Front, 1100f), (Front, 1500f), (Rear, 1200f), (Rear, 1600f) })
            {
                for (float kmh = 20f; kmh <= 250f; kmh += 10f)
                {
                    float sigma = MotorcycleTireRelaxation.LateralRelaxationLength(load, 0f, kmh / 3.6f, tire);
                    Assert.That(sigma, Is.InRange(0.12, 0.45), $"{load} N, {kmh} km/h");
                }
            }
        }

        [Test]
        public void RelaxationLength_GrowsWithSpeed()
        {
            // Sharp et al. (2004), §4.8 y Cossalter (2006), §2.5.7: σ crece con la velocidad.
            foreach (var tire in new[] { Front, Rear })
            {
                Assert.Greater(MotorcycleTireRelaxation.LateralRelaxationLength(1200f, 0f, 70f, tire),
                    MotorcycleTireRelaxation.LateralRelaxationLength(1200f, 0f, 20f, tire));
            }
        }

        [Test]
        public void CarcassStiffnessAtStandstill_IsWithinCossalterRange()
        {
            // Cossalter (2006), §2.8: rigidez lateral estructural de 100 a 250 kN/m. C_Fy0 = 1/a0.
            Assert.That(MotorcycleTireRelaxation.LateralCarcassStiffness(0f, Front), Is.EqualTo(1.0 / 8.633e-6).Within(1.0));
            Assert.That(MotorcycleTireRelaxation.LateralCarcassStiffness(0f, Rear), Is.EqualTo(1.0 / 9.694e-6).Within(1.0));
            foreach (var tire in new[] { Front, Rear })
            {
                Assert.That(MotorcycleTireRelaxation.LateralCarcassStiffness(0f, tire), Is.InRange(100e3, 250e3));
            }
        }

        #endregion

        #region Respuesta transitoria

        [Test]
        public void SlipStep_FollowsExactExponential_ForAnyTimeStep()
        {
            // Pacejka (2006), ec. 7.7 con V y σ constantes: α′/α = 1 − exp(−x/σ), x = distancia rodada.
            const float speed = 100f / 3.6f;
            const float load = 1183f;
            float alpha = 0.3f * DegToRad;
            float sigma = MotorcycleTireRelaxation.LateralRelaxationLength(load, 0f, speed, Front);

            foreach (float dt in new[] { 0.001f, 0.005f, 0.02f })
            {
                var state = new TireRelaxationState();
                var input = Slip(speed, alpha, load);
                float x = 0f;
                while (x < 3f * sigma)
                {
                    float transient = MotorcycleTireRelaxation.Step(ref state, input, Front, dt);
                    x += speed * dt;
                    double exact = 1.0 - Math.Exp(-x / sigma);
                    Assert.That(transient / alpha, Is.EqualTo(exact).Within(1e-3), $"dt = {dt}, x = {x}");
                }
            }
        }

        [Test]
        public void SlipStep_ReachesSixtyThreePercentAfterOneRelaxationLength()
        {
            // Cossalter (2006), §2.5.7: la fuerza llega al 63 % del valor estacionario tras rodar σ.
            const float speed = 100f / 3.6f;
            const float load = 1183f;
            float alpha = 0.3f * DegToRad;
            float sigma = MotorcycleTireRelaxation.LateralRelaxationLength(load, 0f, speed, Front);
            float dt = sigma / speed / 20f;

            var state = new TireRelaxationState();
            var input = Slip(speed, alpha, load);
            TireOutput output = default;
            for (int i = 0; i < 20; i++)
            {
                output = MotorcycleTireModel.EvaluateTire(input, Front, ref state, dt);
            }

            TireOutput steady = MotorcycleTireModel.EvaluateTire(input, Front);
            Assert.That(output.LateralForceN / steady.LateralForceN, Is.EqualTo(1.0 - Math.Exp(-1.0)).Within(0.005));
        }

        [Test]
        public void SinusoidalSlip_HasFirstOrderLag()
        {
            // Respuesta en frecuencia de la ec. 7.7: |H| = 1/√(1 + (ωσ/V)²), fase −atan(ωσ/V).
            const float speed = 30f;
            const float load = 1183f;
            const float dt = 0.001f;
            const double amplitude = 0.004;
            float sigma = MotorcycleTireRelaxation.LateralRelaxationLength(load, 0f, speed, Front);

            foreach (double frequency in new[] { 3.0, 10.0 })
            {
                double w = 2.0 * Math.PI * frequency;
                var state = new TireRelaxationState();
                double re = 0, im = 0;
                for (int i = 0; i < 4000; i++)
                {
                    double t = i * dt;
                    float input = (float)(amplitude * Math.Sin(w * t));
                    float output = MotorcycleTireRelaxation.Step(ref state, Slip(speed, input, load), Front, dt);
                    if (t >= 2.0)
                    {
                        // La entrada se mantiene durante el paso: equivale a la entrada continua retrasada Δt/2.
                        double reference = w * (t + 0.5 * dt);
                        re += output * Math.Sin(reference);
                        im += output * Math.Cos(reference);
                    }
                }

                double gain = 2.0 * Math.Sqrt(re * re + im * im) / 2000.0 / amplitude;
                double phase = Math.Atan2(im, re);
                double lag = w * sigma / speed;
                Assert.That(gain, Is.EqualTo(1.0 / Math.Sqrt(1.0 + lag * lag)).Within(0.005), $"{frequency} Hz");
                Assert.That(phase, Is.EqualTo(-Math.Atan(lag)).Within(0.3 * DegToRad), $"{frequency} Hz");
            }
        }

        [Test]
        public void SlipForceAndMoment_AreLagged()
        {
            // Primer paso de 2 ms tras un escalón de deriva a 100 km/h: x/σ ≈ 0,28, α′/α ≈ 0,24.
            const float speed = 100f / 3.6f;
            var input = Slip(speed, 2f * DegToRad, 1183f);
            var state = new TireRelaxationState();
            TireOutput lagged = MotorcycleTireModel.EvaluateTire(input, Front, ref state, 0.002f);
            TireOutput steady = MotorcycleTireModel.EvaluateTire(input, Front);

            Assert.That(lagged.LateralForceN / steady.LateralForceN, Is.InRange(0.15, 0.4));
            Assert.That(lagged.AligningMomentNm / steady.AligningMomentNm, Is.InRange(0.15, 0.4));
            Assert.That(lagged.SlipAngleRad, Is.EqualTo(state.TransientSlipAngleRad).Within(1e-9));
        }

        [Test]
        public void Camber_ActsWithoutLag()
        {
            // Sharp et al. (2004), §4.8: el camber genera fuerza geométricamente, sin retraso.
            const float speed = 100f / 3.6f;
            var input = Input(speed, 0f, 1500f, 30f * DegToRad);
            var state = new TireRelaxationState();
            TireOutput first = MotorcycleTireModel.EvaluateTire(input, Rear, ref state, 0.002f);
            TireOutput steady = MotorcycleTireModel.EvaluateTire(input, Rear);

            Assert.Greater(steady.LateralForceN, 500f);
            Assert.That(first.LateralForceN, Is.EqualTo(steady.LateralForceN).Within(1e-3 * steady.LateralForceN));
            Assert.That(first.AligningMomentNm, Is.EqualTo(steady.AligningMomentNm).Within(1e-3 * Math.Abs(steady.AligningMomentNm)));
        }

        [Test]
        public void ConstantConditions_ConvergeToSteadyStateModel()
        {
            var input = Slip(20f, 3f * DegToRad, 1500f, 20f * DegToRad);
            foreach (var tire in new[] { Front, Rear })
            {
                var state = new TireRelaxationState();
                TireOutput relaxed = default;
                for (int i = 0; i < 500; i++)
                {
                    relaxed = MotorcycleTireModel.EvaluateTire(input, tire, ref state, 0.002f);
                }

                TireOutput steady = MotorcycleTireModel.EvaluateTire(input, tire);
                Assert.That(relaxed.LateralForceN, Is.EqualTo(steady.LateralForceN).Within(1e-3 * Math.Abs(steady.LateralForceN)));
                Assert.That(relaxed.AligningMomentNm, Is.EqualTo(steady.AligningMomentNm).Within(1e-3 * Math.Abs(steady.AligningMomentNm)));
                Assert.That(relaxed.LongitudinalForceN, Is.EqualTo(steady.LongitudinalForceN).Within(1e-6));
            }
        }

        #endregion

        #region Baja velocidad

        [Test]
        public void AtStandstill_TireActsAsCarcassSpring()
        {
            // Pacejka (2006), ec. 7.5: F_y = C_Fy·v. La llanta se desplaza 1 mm a la izquierda con la moto parada:
            // el punto de contacto queda a su derecha (v > 0) y el suelo empuja la rueda de vuelta, F_y > 0.
            foreach (var tire in new[] { Front, Rear })
            {
                var state = new TireRelaxationState();
                for (int i = 0; i < 100; i++)
                {
                    MotorcycleTireModel.EvaluateTire(Input(0f, -0.01f, 1180f), tire, ref state, 0.001f);
                }

                TireOutput output = MotorcycleTireModel.EvaluateTire(Input(0f, 0f, 1180f), tire, ref state, 0.001f);
                float stiffness = MotorcycleTireRelaxation.LateralCarcassStiffness(0f, tire);

                Assert.That(state.LateralDeflectionM, Is.EqualTo(0.001).Within(1e-6));
                Assert.That(output.LateralForceN, Is.EqualTo(stiffness * 0.001).Within(0.03 * stiffness * 0.001));
            }
        }

        [Test]
        public void AtStandstill_DeflectionIsLimitedNearPeakForce()
        {
            // Pacejka (2006), ec. 7.25: por debajo de V_low la deflexión se congela si supera la del pico y sigue creciendo.
            const float load = 1180f;
            const float dt = 0.001f;
            const float push = -0.1f;
            var state = new TireRelaxationState();
            for (int i = 0; i < 2000; i++)
            {
                MotorcycleTireRelaxation.Step(ref state, Input(0f, push, load), Front, dt);
            }

            float sigma = MotorcycleTireRelaxation.LateralRelaxationLength(load, 0f, 0f, Front);
            float peakSlip = 3f * MotorcycleTireModel.LateralPeak(load, 0f, 1f, Front) / MotorcycleTireModel.CorneringStiffness(load, 0f, Front);
            Assert.IsTrue(state.IsDeflectionLimited);
            Assert.That(state.LateralDeflectionM, Is.InRange(peakSlip * sigma, peakSlip * sigma + Math.Abs(push) * dt + 1e-6));

            // Al invertir el movimiento la deflexión vuelve a cambiar en el primer paso.
            float before = state.LateralDeflectionM;
            MotorcycleTireRelaxation.Step(ref state, Input(0f, -push, load), Front, dt);
            Assert.IsFalse(state.IsDeflectionLimited);
            Assert.That(before - state.LateralDeflectionM, Is.EqualTo(Math.Abs(push) * dt).Within(1e-6));
        }

        [Test]
        public void LowSpeedDamping_FadesWithCosine()
        {
            // Pacejka (2006), ec. 8.128.
            float k0 = Front.LowSpeedDampingNsPerM;
            Assert.That(MotorcycleTireRelaxation.LowSpeedDamping(0f, Front), Is.EqualTo(k0).Within(1e-3));
            Assert.That(MotorcycleTireRelaxation.LowSpeedDamping(-1.25f, Front), Is.EqualTo(0.5 * k0).Within(1e-3));
            Assert.That(MotorcycleTireRelaxation.LowSpeedDamping(2.5f, Front), Is.EqualTo(0.0).Within(1e-9));
            Assert.That(MotorcycleTireRelaxation.LowSpeedDamping(10f, Front), Is.EqualTo(0.0).Within(1e-9));
        }

        [Test]
        public void AtStandstill_LateralOscillationIsDampedOnlyWithLowSpeedDamping()
        {
            // Masa m sobre un neumático parado: oscilación con ω = √(C_Fy/m). Sin el término de Besselink (ec. 7.26) no se
            // amortigua, como observa Pacejka (2006), §7.2.2; con él, ζ = k_V,low0/(2√(C_Fy·m)).
            const float mass = 125f;
            const float dt = 0.001f;
            float load = mass * Gravity;

            foreach (var tire in new[] { Front, Rear })
            {
                var undamped = tire;
                undamped.LowSpeedDampingNsPerM = 0f;
                float stiffness = MotorcycleTireRelaxation.LateralCarcassStiffness(0f, tire);
                double omega = Math.Sqrt(stiffness / mass);
                double zeta = tire.LowSpeedDampingNsPerM / (2.0 * Math.Sqrt(stiffness * mass));

                foreach (bool damped in new[] { true, false })
                {
                    var c = damped ? tire : undamped;
                    var state = new TireRelaxationState();
                    // Se miden los picos de la deflexión, que oscila alrededor de 0 (la posición de la llanta puede desplazarse
                    // décimas de milímetro con el integrador del cuerpo).
                    float velocity = 0.05f, previous = 0f, beforePrevious = 0f;
                    var peaks = new System.Collections.Generic.List<(double time, double value)>();
                    for (int i = 0; i < 3000; i++)
                    {
                        TireOutput output = MotorcycleTireModel.EvaluateTire(Input(0f, velocity, load), c, ref state, dt);
                        velocity += output.LateralForceN / mass * dt;
                        float position = -state.LateralDeflectionM;
                        if (i > 1 && previous > beforePrevious && previous >= position && previous > 0f)
                        {
                            peaks.Add(((i - 1) * dt, previous));
                        }

                        beforePrevious = previous;
                        previous = position;
                    }

                    int n = peaks.Count - 1;
                    double period = (peaks[n].time - peaks[0].time) / n;
                    Assert.That(2.0 * Math.PI / period, Is.EqualTo(omega).Within(0.01 * omega));

                    double ratio = peaks[n].value / peaks[0].value;
                    if (damped)
                    {
                        double measured = -Math.Log(ratio) / (2.0 * Math.PI * n);
                        Assert.That(measured, Is.EqualTo(zeta).Within(0.03 * zeta));
                    }
                    else
                    {
                        Assert.That(ratio, Is.InRange(0.98, 1.02));
                    }
                }
            }
        }

        [Test]
        public void StartingFromStandstill_HasNoSlipAngleJumps()
        {
            // Rampa de 0 a 8 m/s con deriva de 2° y perturbación lateral: α′ es continua al cruzar V_low y no hace falta velocidad mínima.
            var state = new TireRelaxationState();
            float previous = 0f, maxJump = 0f;
            const float dt = 0.001f;
            for (int i = 0; i < 4000; i++)
            {
                float speed = 2f * i * dt;
                float lateral = -speed * MathF.Tan(2f * DegToRad) + 0.02f * MathF.Sin(2f * MathF.PI * 1.5f * i * dt);
                float alpha = MotorcycleTireRelaxation.Step(ref state, Input(speed, lateral, 1183f), Front, dt);
                if (i > 0)
                {
                    maxJump = MathF.Max(maxJump, MathF.Abs(alpha - previous));
                }

                previous = alpha;
            }

            Assert.Less(maxJump, 0.05f * DegToRad);
            Assert.That(previous, Is.EqualTo(2f * DegToRad).Within(0.1f * DegToRad));
        }

        #endregion

        #region Casos límite

        [Test]
        public void WithoutLoad_CarcassUnloads()
        {
            var state = new TireRelaxationState(0.01f);
            TireOutput output = MotorcycleTireModel.EvaluateTire(Input(20f, 1f, 0f), Front, ref state, 0.002f);
            Assert.That(state.LateralDeflectionM, Is.EqualTo(0.0).Within(1e-9));
            Assert.That(output.LateralForceN, Is.EqualTo(0.0).Within(1e-9));
        }

        [Test]
        public void WithoutRelaxationData_MatchesSteadyStateModel()
        {
            var reference = MotorcycleTirePresets.Reference160_70;
            Assert.IsFalse(MotorcycleTireRelaxation.HasRelaxationData(reference));
            foreach (float speed in new[] { 0.5f, 20f })
            {
                var input = Slip(speed, 3f * DegToRad, 1600f, 10f * DegToRad);
                var state = new TireRelaxationState();
                TireOutput relaxed = MotorcycleTireModel.EvaluateTire(input, reference, ref state, 0.002f);
                TireOutput steady = MotorcycleTireModel.EvaluateTire(input, reference);
                Assert.That(relaxed.LateralForceN, Is.EqualTo(steady.LateralForceN).Within(1e-6));
                Assert.That(relaxed.SlipAngleRad, Is.EqualTo(steady.SlipAngleRad).Within(1e-9));
            }
        }

        [Test]
        public void ZeroTimeStep_DoesNotChangeDeflection()
        {
            var state = new TireRelaxationState(0.002f);
            MotorcycleTireRelaxation.Step(ref state, Input(30f, 1f, 1200f), Front, 0f);
            Assert.That(state.LateralDeflectionM, Is.EqualTo(0.002).Within(1e-9));
        }

        [Test]
        public void SameInputs_GiveSameResult()
        {
            var a = new TireRelaxationState();
            var b = new TireRelaxationState();
            for (int i = 0; i < 200; i++)
            {
                var input = Input(5f + 0.1f * i, MathF.Sin(0.1f * i), 1200f, 0.3f);
                TireOutput oa = MotorcycleTireModel.EvaluateTire(input, Rear, ref a, 0.002f);
                TireOutput ob = MotorcycleTireModel.EvaluateTire(input, Rear, ref b, 0.002f);
                Assert.IsTrue(oa.LateralForceN == ob.LateralForceN && oa.AligningMomentNm == ob.AligningMomentNm);
            }
        }

        #endregion
    }
}
