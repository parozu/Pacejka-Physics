using System;
using NUnit.Framework;

namespace Parozu.PacejkaPhysics.Tests.EditMode
{
    public class MotorcycleTireContactTests
    {
        const float DegToRad = (float)(Math.PI / 180.0);
        static readonly MotorcycleTireGeometry Rear = MotorcycleTirePresets.Rear180_55Geometry;

        [Test]
        public void NormalLoad_IsStiffnessTimesDeflection()
        {
            Assert.That(MotorcycleTireContact.NormalLoad(0.01f, 0f, Rear), Is.EqualTo(1410f).Within(1e-2f));
        }

        [Test]
        public void NormalLoad_IsZeroWithoutDeflection_AndNeverNegative()
        {
            var g = Rear;
            g.RadialDampingNsPerM = 1000f;
            Assert.That(MotorcycleTireContact.NormalLoad(0f, 0f, g), Is.EqualTo(0f));
            Assert.That(MotorcycleTireContact.NormalLoad(-0.01f, 0f, g), Is.EqualTo(0f));
            Assert.That(MotorcycleTireContact.NormalLoad(0.001f, -5f, g), Is.EqualTo(0f), "Un rebote rápido no puede tirar del suelo.");
        }

        [Test]
        public void EffectiveRollingRadius_Upright_IsUnloadedRadiusMinusEtaRho()
        {
            // Pacejka (2006), §8.3.1: r_e = r_f − η·ρ.
            float re = MotorcycleTireContact.EffectiveRollingRadius(0f, 0.01f, Rear);
            Assert.That(re, Is.EqualTo(Rear.UnloadedRadiusM - 0.3f * 0.01f).Within(1e-6f));
        }

        [Test]
        public void EffectiveRollingRadius_DecreasesWithCamber()
        {
            // Toro: el contacto se acerca al eje al inclinar (Cossalter, 2006, §1.6).
            float upright = MotorcycleTireContact.EffectiveRollingRadius(0f, 0f, Rear);
            float leaned = MotorcycleTireContact.EffectiveRollingRadius(50f * DegToRad, 0f, Rear);
            Assert.That(upright - leaned, Is.EqualTo(Rear.CrownRadiusM * (1f - MathF.Cos(50f * DegToRad))).Within(1e-6f));
        }

        [Test]
        public void WheelCenterHeight_Upright_IsUnloadedRadius()
        {
            Assert.That(MotorcycleTireContact.WheelCenterHeight(0f, 0f, Rear), Is.EqualTo(Rear.UnloadedRadiusM).Within(1e-6f));
        }

        [Test]
        public void WheelCenterHeight_FollowsTorusGeometry()
        {
            // Pacejka (2006), ec. 11.5: con sección redonda, el centro baja menos que con un disco fino.
            float g = 45f * DegToRad;
            float torus = MotorcycleTireContact.WheelCenterHeight(g, 0f, Rear);
            float thinDisc = Rear.UnloadedRadiusM * MathF.Cos(g);
            Assert.That(torus, Is.EqualTo((Rear.UnloadedRadiusM - Rear.CrownRadiusM) * MathF.Cos(g) + Rear.CrownRadiusM).Within(1e-6f));
            Assert.Greater(torus, thinDisc);
        }

        [Test]
        public void ContactLateralOffset_IsCrownRadiusTimesTanCamber()
        {
            float g = 40f * DegToRad;
            Assert.That(MotorcycleTireContact.ContactLateralOffset(g, Rear), Is.EqualTo(Rear.CrownRadiusM * MathF.Tan(g)).Within(1e-6f));
        }

        [Test]
        public void GeometryPresets_RadiiMatchTyreDesignation()
        {
            // R0 = diámetro de llanta / 2 + perfil·anchura: 120/70 ZR17 y 180/55 ZR17.
            Assert.That(MotorcycleTirePresets.Front120_70Geometry.UnloadedRadiusM, Is.EqualTo(17f * 0.0254f / 2f + 0.70f * 0.120f).Within(1e-3f));
            Assert.That(MotorcycleTirePresets.Rear180_55Geometry.UnloadedRadiusM, Is.EqualTo(17f * 0.0254f / 2f + 0.55f * 0.180f).Within(1e-3f));
        }
    }
}
