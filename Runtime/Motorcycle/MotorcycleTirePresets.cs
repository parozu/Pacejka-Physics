namespace Parozu.PacejkaPhysics
{
    /// <summary>
    /// Juegos de coeficientes publicados en Sharp, R. S., Evangelou, S. y Limebeer, D. J. N. (2004).
    /// Advances in the modelling of motorcycle dynamics. Multibody System Dynamics, 12(3), 251–283.
    /// </summary>
    public static class MotorcycleTirePresets
    {
        /// <summary>
        /// Geometría del delantero 120/70 ZR17.
        /// R<sub>0</sub> = 17″/2 + 0,70·120 mm = 0,300 m (designación ISO del neumático; Cossalter, 2006, §3.4.1, ej. 6: 0,30 m).
        /// r<sub>c</sub> = 0,06 m (Sharp et al., 2004, §4.3). k<sub>z</sub> = 130 kN/m (Sharp et al., 2004, tabla A.V; Cossalter, 2006, §5.11, ej. 18).
        /// </summary>
        public static MotorcycleTireGeometry Front120_70Geometry => new MotorcycleTireGeometry
        {
            UnloadedRadiusM = 0.300f,
            CrownRadiusM = 0.06f,
            RadialStiffnessNPerM = 130000f,
            RadialDampingNsPerM = 0f,
            RollingRadiusDeflectionGradient = 0.3f
        };

        /// <summary>
        /// Geometría del trasero 180/55 ZR17.
        /// R<sub>0</sub> = 17″/2 + 0,55·180 mm = 0,315 m (designación ISO del neumático; Cossalter, 2006, §3.4.1, ej. 6: 0,32 m).
        /// r<sub>c</sub> = 0,09 m (Sharp et al., 2004, §4.3). k<sub>z</sub> = 141 kN/m (Sharp et al., 2004, tabla A.V).
        /// </summary>
        public static MotorcycleTireGeometry Rear180_55Geometry => new MotorcycleTireGeometry
        {
            UnloadedRadiusM = 0.315f,
            CrownRadiusM = 0.09f,
            RadialStiffnessNPerM = 141000f,
            RadialDampingNsPerM = 0f,
            RollingRadiusDeflectionGradient = 0.3f
        };

        /// <summary>
        /// Neumático delantero 120/70 ZR17. F<sub>z0</sub> = 1100 N.
        /// Lateral: tabla II (fila central). Longitudinal: tabla I con p<sub>Dx1</sub> y p<sub>Dx2</sub> de §4.5.
        /// </summary>
        public static MotorcycleTireCoefficients Front120_70 => new MotorcycleTireCoefficients
        {
            NominalLoadN = 1100f,
            Cx = 1.6064f, PDx1 = 1.381f, PDx2 = -0.04143f,
            PEx1 = 0.0263f, PEx2 = 0.27056f, PEx3 = -0.0769f, PEx4 = 1.1268f,
            PKx1 = 25.94f, PKx2 = -4.233f, PKx3 = 0.3369f,
            Cy = 0.8327f, PDy1 = 1.3f, PDy2 = 0f, PDy3 = 0f,
            PEy1 = -1.2556f, PEy2 = -3.2068f, PEy4 = -3.998f,
            PKy1 = 22.841f, PKy2 = 2.1578f, PKy3 = 2.5058f, PKy4 = -0.08088f, PKy5 = -0.22882f,
            PKy6 = 0.69677f, PKy7 = -0.03077f,
            CGamma = 0.86765f, EGamma = -15.815f
        };

        /// <summary>
        /// Neumático trasero 180/55 ZR17. F<sub>z0</sub> = 1600 N.
        /// Lateral: tabla II (fila inferior). Longitudinal: tabla I con p<sub>Dx1</sub> y p<sub>Dx2</sub> de §4.5.
        /// </summary>
        public static MotorcycleTireCoefficients Rear180_55 => new MotorcycleTireCoefficients
        {
            NominalLoadN = 1600f,
            Cx = 1.6064f, PDx1 = 1.355f, PDx2 = -0.0603f,
            PEx1 = 0.0263f, PEx2 = 0.27056f, PEx3 = -0.0769f, PEx4 = 1.1268f,
            PKx1 = 25.94f, PKx2 = -4.233f, PKx3 = 0.3369f,
            Cy = 0.9f, PDy1 = 1.3f, PDy2 = 0f, PDy3 = 0f,
            PEy1 = -2.2227f, PEy2 = -1.669f, PEy4 = -4.288f,
            PKy1 = 15.791f, PKy2 = 1.6935f, PKy3 = 1.4604f, PKy4 = 0.669f, PKy5 = 0.18708f,
            PKy6 = 0.45512f, PKy7 = 0.013293f,
            CGamma = 0.61397f, EGamma = -19.99f
        };

        /// <summary>
        /// Neumático 160/70 ZR17. F<sub>z0</sub> = 1600 N. Tablas I y II (fila superior).
        /// Identificado a partir de las medidas de Pacejka (2006), Fig. 11.31. Se usa para validar la implementación.
        /// </summary>
        public static MotorcycleTireCoefficients Reference160_70 => new MotorcycleTireCoefficients
        {
            NominalLoadN = 1600f,
            Cx = 1.6064f, PDx1 = 1.2017f, PDx2 = -0.0922f,
            PEx1 = 0.0263f, PEx2 = 0.27056f, PEx3 = -0.0769f, PEx4 = 1.1268f,
            PKx1 = 25.94f, PKx2 = -4.233f, PKx3 = 0.3369f,
            Cy = 0.93921f, PDy1 = 1.1524f, PDy2 = -0.01794f, PDy3 = -0.06531f,
            PEy1 = -0.94635f, PEy2 = -0.09845f, PEy4 = -1.6416f,
            PKy1 = 26.601f, PKy2 = 1.0167f, PKy3 = 1.4989f, PKy4 = 0.52567f, PKy5 = -0.24064f,
            PKy6 = 0.7667f, PKy7 = 0f,
            CGamma = 0.50732f, EGamma = -4.7481f
        };
    }
}
