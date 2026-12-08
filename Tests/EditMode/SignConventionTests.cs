using NUnit.Framework;

namespace Parozu.PacejkaPhysics.Tests.EditMode
{
    /// <summary>
    /// Comprueba la convención de signos "SAE adaptada" de Pacejka (2006), Apéndice 1:
    /// x delante, y derecha, z abajo; κ = (Ω·Re − Vx)/Vx; tan α = −Vy/Vx; γ &gt; 0 inclinado a la derecha.
    /// </summary>
    public class SignConventionTests
    {
        const float Radius = 0.3f;
        const float Speed = 20f;

        static TireParameters Tire()
        {
            return new TireParameters
            {
                Longitudinal = new PacejkaCurveParams { B = 10f, C = 1.65f, D = 1f, E = 0f },
                Lateral = new PacejkaCurveParams { B = 8f, C = 1.3f, D = 1f, E = 0f },
                Camber = new CamberInfluenceParams { ShiftHorizontalPerRad = 0.03f, ShiftVerticalPerRad = 0.35f },
                LoadSensitivity = new LoadSensitivityParams { NominalLoadN = 1000f }
            };
        }

        static TireInput Rolling(float wheelSpeedFactor = 1f, float lateralSpeed = 0f, float camberRad = 0f)
        {
            return new TireInput
            {
                NormalLoadN = 1000f,
                ForwardSpeedMps = Speed,
                LateralSpeedMps = lateralSpeed,
                WheelAngularVelocityRadPerSec = Speed / Radius * wheelSpeedFactor,
                EffectiveRadiusM = Radius,
                CamberAngleRad = camberRad,
                SurfaceFriction = 1f
            };
        }

        [Test]
        public void Traction_WheelFasterThanGround_GivesPositiveKappaAndForwardForce()
        {
            var output = MagicFormula.EvaluateTire(Rolling(wheelSpeedFactor: 1.1f), Tire());

            Assert.Greater(output.LongitudinalSlip, 0f);
            Assert.Greater(output.LongitudinalForceN, 0f);
        }

        [Test]
        public void LockedWheel_GivesKappaMinusOneAndBackwardForce()
        {
            var output = MagicFormula.EvaluateTire(Rolling(wheelSpeedFactor: 0f), Tire());

            Assert.That(output.LongitudinalSlip, Is.EqualTo(-1f).Within(1e-5f));
            Assert.Less(output.LongitudinalForceN, 0f);
        }

        [Test]
        public void SlidingToTheRight_GivesNegativeAlphaAndForceToTheLeft()
        {
            var output = MagicFormula.EvaluateTire(Rolling(lateralSpeed: +1f), Tire());

            Assert.Less(output.SlipAngleRad, 0f);
            Assert.Less(output.LateralForceN, 0f, "La fuerza lateral debe oponerse al derrape.");
        }

        [Test]
        public void SlidingToTheLeft_GivesPositiveAlphaAndForceToTheRight()
        {
            var output = MagicFormula.EvaluateTire(Rolling(lateralSpeed: -1f), Tire());

            Assert.Greater(output.SlipAngleRad, 0f);
            Assert.Greater(output.LateralForceN, 0f);
        }

        [Test]
        public void LateralForce_IsAntisymmetricInSlipAngle_WithoutCamber()
        {
            float right = MagicFormula.EvaluateTire(Rolling(lateralSpeed: +1.5f), Tire()).LateralForceN;
            float left = MagicFormula.EvaluateTire(Rolling(lateralSpeed: -1.5f), Tire()).LateralForceN;

            Assert.That(left, Is.EqualTo(-right).Within(1e-3f));
        }

        [Test]
        public void LeaningRight_PositiveCamber_PushesToTheRight()
        {
            var output = MagicFormula.EvaluateTire(Rolling(camberRad: 0.5f), Tire());
            Assert.Greater(output.LateralForceN, 0f);
        }

        [Test]
        public void LeaningLeft_NegativeCamber_PushesToTheLeft()
        {
            var output = MagicFormula.EvaluateTire(Rolling(camberRad: -0.5f), Tire());
            Assert.Less(output.LateralForceN, 0f);
        }
    }
}
