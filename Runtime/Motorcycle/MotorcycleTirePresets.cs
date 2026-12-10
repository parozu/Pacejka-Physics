namespace Parozu.PacejkaPhysics
{
    /// <summary>
    /// Juegos de coeficientes publicados en Sharp, R. S., Evangelou, S. y Limebeer, D. J. N. (2004).
    /// Advances in the modelling of motorcycle dynamics. Multibody System Dynamics, 12(3), 251–283.
    /// </summary>
    /// <remarks>
    /// <para>
    /// Momento autoalineante: tabla III del artículo, con R<sub>0</sub> = radio de corona (§4.3).
    /// </para>
    /// <para>
    /// Resistencia a la rodadura: coeficientes de la forma de Pacejka (2006, ec. 9.231) ajustados por mínimos cuadrados a la
    /// fórmula de Cooper (Cossalter, 2006, §2.3) entre 0 y 165 km/h, con V<sub>0</sub> = 16,7 m/s y las presiones mínimas de
    /// Michelin en MotoGP (1,80 bar delante y 1,68 bar detrás). Error máximo frente a Cooper: 8 % en ese rango.
    /// Desde la v0.8.1, por encima de 165 km/h (45,83 m/s, final del ajuste) f<sub>r</sub> se mantiene constante: extrapolar el
    /// término V⁴ daba 0,36 a 360 km/h, un 54 % más que la rama de alta velocidad de Cooper, y una velocidad máxima de ≈ 332 km/h.
    /// </para>
    /// <para>
    /// Deslizamiento combinado: Sharp et al. (2004), §4.4, ajustado al 160/70 a 3 kN con los datos de Pacejka (2002). Según su §4.6,
    /// los mismos coeficientes se aplican al 120/70 y al 180/55.
    /// </para>
    /// <para>
    /// Relajación lateral: ajuste cuadrático en velocidad de Sharp et al. (2004), §4.8, para los mismos 120/70 y 180/55:
    /// σ = K<sub>yα</sub>·(a<sub>0</sub> + a<sub>1</sub>·V + a<sub>2</sub>·V²). Amortiguamiento de baja velocidad
    /// k<sub>V,low0</sub> = τ·C<sub>Fy0</sub> con la constante de tiempo de la carcasa τ = k<sub>V,low0</sub>/C<sub>Fx</sub> = 770/300 000 =
    /// 2,57 ms de Pacejka (2006), tabla 8.4 (C<sub>Fx</sub> = B<sub>x</sub>·C<sub>x</sub>·D<sub>x</sub>/σ<sub>κ</sub>) y C<sub>Fy0</sub> = 1/a<sub>0</sub>:
    /// 297 N·s/m delante y 265 N·s/m detrás.
    /// </para>
    /// </remarks>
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
            CGamma = 0.86765f, EGamma = -15.815f,
            AligningMomentReferenceRadiusM = 0.06f,
            QCz1 = 1.0917f, QBz1 = 10.486f, QBz2 = -0.001154f, QBz5 = -0.68973f, QBz6 = 1.0411f, QBz9 = 27.445f, QBz10 = -1.0792f,
            QDz1 = 0.19796f, QDz2 = 0.06563f, QDz3 = 0.2199f, QDz4 = 0.21866f, QDz8 = 0.3682f, QDz9 = 0.1218f, QDz10 = 0.25439f, QDz11 = -0.17873f,
            QEz1 = -0.91586f, QEz2 = 0.11625f, QEz5 = 1.4387f, QHz3 = -0.003789f, QHz4 = -0.01557f,
            QSy1 = 0.01708f, QSy3 = 0.00500f, QSy4 = 2.268e-4f, ReferenceSpeedMps = 16.7f, RollingResistanceMaxSpeedMps = 45.83f,
            RBx1 = 13.476f, RBx2 = 11.354f, CxAlpha = 1.1231f, RBy1 = 7.7856f, RBy2 = 8.1697f, RBy3 = -0.05914f, CyKappa = 1.0533f,
            CarcassCompliance0 = 8.633e-6f, CarcassCompliance1 = 3.725e-8f, CarcassCompliance2 = 8.389e-10f,
            LowSpeedDampingNsPerM = 297f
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
            CGamma = 0.61397f, EGamma = -19.99f,
            AligningMomentReferenceRadiusM = 0.09f,
            QCz1 = 1.3153f, QBz1 = 10.041f, QBz2 = -1.61e-8f, QBz5 = -0.76784f, QBz6 = 0.73422f, QBz9 = 16.39f, QBz10 = -0.35549f,
            QDz1 = 0.26331f, QDz2 = 0.030987f, QDz3 = -0.62013f, QDz4 = 0.98524f, QDz8 = 0.50453f, QDz9 = 0.36312f, QDz10 = -0.19168f, QDz11 = -0.40709f,
            QEz1 = -0.19924f, QEz2 = -0.017638f, QEz5 = 3.6511f, QHz3 = -0.028448f, QHz4 = -0.009862f,
            QSy1 = 0.01769f, QSy3 = 0.00536f, QSy4 = 2.430e-4f, ReferenceSpeedMps = 16.7f, RollingResistanceMaxSpeedMps = 45.83f,
            RBx1 = 13.476f, RBx2 = 11.354f, CxAlpha = 1.1231f, RBy1 = 7.7856f, RBy2 = 8.1697f, RBy3 = -0.05914f, CyKappa = 1.0533f,
            CarcassCompliance0 = 9.694e-6f, CarcassCompliance1 = -1.333e-8f, CarcassCompliance2 = 1.898e-9f,
            LowSpeedDampingNsPerM = 265f
        };

        /// <summary>
        /// Neumático 160/70 ZR17. F<sub>z0</sub> = 1600 N. Tablas I, II y III (fila superior).
        /// Identificado a partir de las medidas de Pacejka (2006), Fig. 11.31 y 11.32. Se usa para validar la implementación.
        /// </summary>
        /// <remarks>
        /// <b>Momento autoalineante válido solo hasta ≈ 2,3 kN.</b> Con los q<sub>Ez</sub> publicados, E<sub>t</sub> = −3,92 + 10,81·df<sub>z</sub>
        /// supera 1 a partir de F<sub>z</sub> ≈ 2,3 kN, incumpliendo la restricción del propio artículo, y la curva a 3 kN no
        /// se parece a la de su Fig. 9. Probable errata de la tabla III. Sin datos de resistencia a la rodadura (q<sub>sy</sub> = 0)
        /// ni de relajación (a<sub>0</sub> = 0): con estado de relajación usa la deriva estacionaria.
        /// </remarks>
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
            CGamma = 0.50732f, EGamma = -4.7481f,
            AligningMomentReferenceRadiusM = 0.08f,
            QCz1 = 1.3115f, QBz1 = 10.354f, QBz2 = 4.3004f, QBz5 = -0.34033f, QBz6 = -0.13202f, QBz9 = 10.118f, QBz10 = -1.0508f,
            QDz1 = 0.20059f, QDz2 = 0.05282f, QDz3 = -0.21116f, QDz4 = -0.15941f, QDz8 = 0.30941f, QDz9 = 0f, QDz10 = 0.10037f, QDz11 = 0f,
            QEz1 = -3.9247f, QEz2 = 10.809f, QEz5 = 0.9836f, QHz3 = -0.04908f, QHz4 = 0f,
            QSy1 = 0f, QSy3 = 0f, QSy4 = 0f, ReferenceSpeedMps = 16.7f,
            RBx1 = 13.476f, RBx2 = 11.354f, CxAlpha = 1.1231f, RBy1 = 7.7856f, RBy2 = 8.1697f, RBy3 = -0.05914f, CyKappa = 1.0533f,
            CarcassCompliance0 = 0f, CarcassCompliance1 = 0f, CarcassCompliance2 = 0f,
            LowSpeedDampingNsPerM = 0f
        };
    }
}
