using System;

namespace Parozu.PacejkaPhysics
{
    /// <summary>
    /// Geometría y rigidez radial de un neumático de moto de sección circular (modelo toroidal).
    /// </summary>
    /// <remarks>
    /// El neumático se modela como un toro: la circunferencia de los centros de corona tiene radio
    /// R<sub>0</sub> − r<sub>c</sub> y la sección transversal es un círculo de radio r<sub>c</sub>
    /// (Cossalter, 2006, §1.6–1.7; Sharp, Evangelou y Limebeer, 2004, §3).
    /// </remarks>
    [Serializable]
    public struct MotorcycleTireGeometry
    {
        /// <summary>Radio libre (sin carga) del neumático R<sub>0</sub> (m).</summary>
        public float UnloadedRadiusM;

        /// <summary>Radio de corona r<sub>c</sub>: radio de la sección transversal del neumático (m).</summary>
        public float CrownRadiusM;

        /// <summary>Rigidez radial k<sub>z</sub> (N/m): F<sub>z</sub> = k<sub>z</sub>·ρ.</summary>
        public float RadialStiffnessNPerM;

        /// <summary>
        /// Amortiguamiento radial c<sub>z</sub> (N·s/m). Cossalter (2006, §5.13.2) lo considera despreciable
        /// frente al de las suspensiones; los presets usan 0.
        /// </summary>
        public float RadialDampingNsPerM;

        /// <summary>
        /// Gradiente del radio efectivo de rodadura con la deflexión, η = −∂r<sub>e</sub>/∂ρ (adimensional).
        /// Pacejka (2006), §8.3.1 y §10.1.5: η ≈ 0,3.
        /// </summary>
        public float RollingRadiusDeflectionGradient;
    }

    /// <summary>
    /// Relaciones escalares de la geometría de contacto del neumático toroidal. Funciones puras.
    /// </summary>
    public static class MotorcycleTireContact
    {
        /// <summary>
        /// Carga normal F<sub>z</sub> = k<sub>z</sub>·ρ + c<sub>z</sub>·dρ/dt (N), nunca negativa
        /// (Pacejka, 2006, ec. 11.E68; Sharp et al., 2004, §3).
        /// </summary>
        /// <param name="deflectionM">Deflexión radial ρ (m), positiva al comprimir. Si es ≤ 0 devuelve 0.</param>
        /// <param name="deflectionRateMps">Velocidad de deflexión dρ/dt (m/s).</param>
        /// <param name="geometry">Geometría del neumático.</param>
        public static float NormalLoad(float deflectionM, float deflectionRateMps, in MotorcycleTireGeometry geometry)
        {
            if (deflectionM <= 0f)
            {
                return 0f;
            }

            return MathF.Max(0f, geometry.RadialStiffnessNPerM * deflectionM + geometry.RadialDampingNsPerM * deflectionRateMps);
        }

        /// <summary>
        /// Radio efectivo de rodadura r<sub>e</sub> = (R<sub>0</sub> − r<sub>c</sub>) + r<sub>c</sub>·cos γ − η·ρ (m).
        /// </summary>
        /// <remarks>
        /// El término geométrico es la distancia del punto de contacto al eje de la rueda en el toro
        /// (Cossalter, 2006, §1.6). El término −η·ρ es la reducción por deflexión de Pacejka (2006), §8.3.1.
        /// </remarks>
        public static float EffectiveRollingRadius(float camberAngleRad, float deflectionM, in MotorcycleTireGeometry geometry)
        {
            float torusRadius = geometry.UnloadedRadiusM - geometry.CrownRadiusM;
            float rho = MathF.Max(0f, deflectionM);
            return torusRadius + geometry.CrownRadiusM * MathF.Cos(camberAngleRad) - geometry.RollingRadiusDeflectionGradient * rho;
        }

        /// <summary>
        /// Altura del centro de la rueda sobre el suelo h = (R<sub>0</sub> − r<sub>c</sub>)·cos γ + r<sub>c</sub> − ρ (m).
        /// </summary>
        /// <remarks>Pacejka (2006), §11.2.1, ec. 11.5; Cossalter (2006), §1.7.1.</remarks>
        public static float WheelCenterHeight(float camberAngleRad, float deflectionM, in MotorcycleTireGeometry geometry)
        {
            float torusRadius = geometry.UnloadedRadiusM - geometry.CrownRadiusM;
            return torusRadius * MathF.Cos(camberAngleRad) + geometry.CrownRadiusM - deflectionM;
        }

        /// <summary>
        /// Desplazamiento lateral del punto de contacto respecto a la intersección del plano de la rueda con el suelo:
        /// r<sub>c</sub>·tan γ (m), hacia el lado al que se inclina la rueda.
        /// </summary>
        /// <remarks>
        /// Es el brazo que produce el momento de vuelco del modelo de disco fino, M<sub>x</sub> = −r<sub>c</sub>·F<sub>z</sub>·tan γ
        /// (Pacejka, 2006, ec. 11.60). Con el modelo toroidal no hace falta añadir M<sub>x</sub>: aparece al aplicar
        /// la fuerza en el punto de contacto real (Sharp et al., 2004, §3).
        /// </remarks>
        public static float ContactLateralOffset(float camberAngleRad, in MotorcycleTireGeometry geometry)
        {
            return geometry.CrownRadiusM * MathF.Tan(camberAngleRad);
        }
    }
}
