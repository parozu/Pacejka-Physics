using System;

namespace Parozu.PacejkaPhysics
{
    /// <summary>
    /// Coeficientes de la Fórmula Mágica para neumáticos de moto en deslizamiento puro: fuerzas, momento
    /// autoalineante, resistencia a la rodadura, deslizamiento combinado y relajación lateral.
    /// </summary>
    /// <remarks>
    /// <para>
    /// Fuerzas y momento autoalineante: Sharp, Evangelou y Limebeer (2004), §4.1–4.3, ec. (1)–(22), versión simétrica
    /// (sin desplazamientos S_H ni S_V) de Pacejka (2006), §11.6.1, ec. 11.E9–11.E49.
    /// Resistencia a la rodadura: forma de Pacejka (2006), ec. 9.231.
    /// Deslizamiento combinado: Sharp et al. (2004), §4.4, ec. (23)–(31).
    /// Relajación lateral: Sharp et al. (2004), §4.8, con el modelo de un punto de contacto de Pacejka (2006), §7.2.
    /// Los nombres siguen la notación del artículo (p<sub>Dx1</sub> → <c>PDx1</c>, q<sub>Bz1</sub> → <c>QBz1</c>…).
    /// </para>
    /// <para>
    /// Los ángulos de las ecuaciones están en radianes. Juegos de valores publicados en <see cref="MotorcycleTirePresets"/>.
    /// </para>
    /// </remarks>
    [Serializable]
    public struct MotorcycleTireCoefficients
    {
        /// <summary>Carga nominal de referencia F<sub>z0</sub> (N). Debe ser &gt; 0.</summary>
        public float NominalLoadN;

        // ── Fuerza longitudinal, ec. (1)–(6) ──────────────────────────────────────

        /// <summary>Factor de forma longitudinal C<sub>x</sub>.</summary>
        public float Cx;

        /// <summary>Coeficiente de pico longitudinal a carga nominal, p<sub>Dx1</sub>.</summary>
        public float PDx1;

        /// <summary>Variación del pico longitudinal con la carga, p<sub>Dx2</sub>.</summary>
        public float PDx2;

        /// <summary>Curvatura longitudinal a carga nominal, p<sub>Ex1</sub>.</summary>
        public float PEx1;

        /// <summary>Variación de la curvatura longitudinal con la carga, p<sub>Ex2</sub>.</summary>
        public float PEx2;

        /// <summary>Variación cuadrática de la curvatura longitudinal con la carga, p<sub>Ex3</sub>.</summary>
        public float PEx3;

        /// <summary>Asimetría de la curvatura entre tracción y frenada, p<sub>Ex4</sub>.</summary>
        public float PEx4;

        /// <summary>Rigidez de deslizamiento longitudinal por unidad de carga, p<sub>Kx1</sub>.</summary>
        public float PKx1;

        /// <summary>Variación de la rigidez longitudinal con la carga, p<sub>Kx2</sub>.</summary>
        public float PKx2;

        /// <summary>Variación exponencial de la rigidez longitudinal con la carga, p<sub>Kx3</sub>.</summary>
        public float PKx3;

        // ── Fuerza lateral, ec. (7)–(13) ──────────────────────────────────────────

        /// <summary>Factor de forma de la parte de deriva, C<sub>y</sub>. Se exige C<sub>y</sub> + C<sub>γ</sub> &lt; 2.</summary>
        public float Cy;

        /// <summary>Coeficiente de pico lateral a carga nominal, p<sub>Dy1</sub>.</summary>
        public float PDy1;

        /// <summary>Variación exponencial del pico lateral con la carga, p<sub>Dy2</sub>.</summary>
        public float PDy2;

        /// <summary>Variación del pico lateral con γ², p<sub>Dy3</sub>.</summary>
        public float PDy3;

        /// <summary>Curvatura lateral, p<sub>Ey1</sub>.</summary>
        public float PEy1;

        /// <summary>Variación de la curvatura lateral con γ², p<sub>Ey2</sub>.</summary>
        public float PEy2;

        /// <summary>Asimetría de la curvatura lateral con γ·sgn(α), p<sub>Ey4</sub>.</summary>
        public float PEy4;

        /// <summary>Rigidez de deriva máxima por unidad de carga nominal, p<sub>Ky1</sub>.</summary>
        public float PKy1;

        /// <summary>Forma de la curva rigidez de deriva frente a carga, p<sub>Ky2</sub>.</summary>
        public float PKy2;

        /// <summary>Carga relativa del máximo de rigidez de deriva, p<sub>Ky3</sub>.</summary>
        public float PKy3;

        /// <summary>Variación con γ² de la carga del máximo de rigidez de deriva, p<sub>Ky4</sub>.</summary>
        public float PKy4;

        /// <summary>Reducción de la rigidez de deriva con γ², p<sub>Ky5</sub>.</summary>
        public float PKy5;

        /// <summary>Rigidez de camber por unidad de carga, p<sub>Ky6</sub>.</summary>
        public float PKy6;

        /// <summary>Variación de la rigidez de camber con la carga, p<sub>Ky7</sub>.</summary>
        public float PKy7;

        /// <summary>Factor de forma de la parte de camber, C<sub>γ</sub>.</summary>
        public float CGamma;

        /// <summary>Curvatura de la parte de camber, E<sub>γ</sub>. Debe ser &lt; 1.</summary>
        public float EGamma;

        // ── Momento autoalineante, ec. (14)–(22) ──────────────────────────────────

        /// <summary>
        /// Radio de referencia R<sub>0</sub> de las ec. (19) y (22) (m). En Sharp et al. (2004), §4.3, es el
        /// <b>radio de corona</b> del neumático, no el radio de la rueda: los coeficientes q<sub>Dz</sub> se ajustaron con él.
        /// </summary>
        public float AligningMomentReferenceRadiusM;

        /// <summary>Factor de forma del rastro neumático, C<sub>t</sub> (q<sub>Cz1</sub> en Pacejka). Debe ser &gt; 0.</summary>
        public float QCz1;

        /// <summary>Rigidez del rastro a carga nominal, q<sub>Bz1</sub>.</summary>
        public float QBz1;

        /// <summary>Variación de la rigidez del rastro con la carga, q<sub>Bz2</sub>.</summary>
        public float QBz2;

        /// <summary>Variación de la rigidez del rastro con |γ|, q<sub>Bz5</sub>.</summary>
        public float QBz5;

        /// <summary>Variación de la rigidez del rastro con γ², q<sub>Bz6</sub>.</summary>
        public float QBz6;

        /// <summary>Rigidez del momento residual, q<sub>Bz9</sub>.</summary>
        public float QBz9;

        /// <summary>Rigidez del momento residual proporcional a B<sub>y</sub>·C<sub>y</sub>, q<sub>Bz10</sub>.</summary>
        public float QBz10;

        /// <summary>Pico del rastro neumático a carga nominal (relativo a R<sub>0</sub>), q<sub>Dz1</sub>.</summary>
        public float QDz1;

        /// <summary>Variación del pico del rastro con la carga, q<sub>Dz2</sub>.</summary>
        public float QDz2;

        /// <summary>Variación del pico del rastro con |γ|, q<sub>Dz3</sub>.</summary>
        public float QDz3;

        /// <summary>Variación del pico del rastro con γ², q<sub>Dz4</sub>.</summary>
        public float QDz4;

        /// <summary>Momento residual proporcional a γ, q<sub>Dz8</sub>.</summary>
        public float QDz8;

        /// <summary>Variación con la carga del momento residual proporcional a γ, q<sub>Dz9</sub>.</summary>
        public float QDz9;

        /// <summary>Momento residual proporcional a γ·|γ|, q<sub>Dz10</sub>.</summary>
        public float QDz10;

        /// <summary>Variación con la carga del momento residual proporcional a γ·|γ|, q<sub>Dz11</sub>.</summary>
        public float QDz11;

        /// <summary>Curvatura del rastro a carga nominal, q<sub>Ez1</sub>. Se exige E<sub>t</sub> &lt; 1.</summary>
        public float QEz1;

        /// <summary>Variación de la curvatura del rastro con la carga, q<sub>Ez2</sub>.</summary>
        public float QEz2;

        /// <summary>Variación de la curvatura del rastro con γ, q<sub>Ez5</sub>.</summary>
        public float QEz5;

        /// <summary>Desplazamiento del momento residual proporcional a γ, q<sub>Hz3</sub>.</summary>
        public float QHz3;

        /// <summary>Variación con la carga del desplazamiento del momento residual, q<sub>Hz4</sub>.</summary>
        public float QHz4;

        // ── Resistencia a la rodadura, Pacejka (2006) ec. 9.231 ───────────────────

        /// <summary>Coeficiente de resistencia a la rodadura a velocidad nula, q<sub>sy1</sub>.</summary>
        public float QSy1;

        /// <summary>Término lineal en |V<sub>x</sub>/V<sub>0</sub>|, q<sub>sy3</sub>.</summary>
        public float QSy3;

        /// <summary>Término en (V<sub>x</sub>/V<sub>0</sub>)⁴, q<sub>sy4</sub>.</summary>
        public float QSy4;

        /// <summary>Velocidad de referencia V<sub>0</sub> de la resistencia a la rodadura (m/s). Debe ser &gt; 0.</summary>
        public float ReferenceSpeedMps;

        /// <summary>
        /// Velocidad máxima del ajuste de f<sub>r</sub> (m/s). Por encima, f<sub>r</sub> se mantiene en su valor a esta velocidad en lugar de
        /// extrapolar el término V⁴. Con 0 no hay límite.
        /// </summary>
        public float RollingResistanceMaxSpeedMps;

        // ── Deslizamiento combinado, Sharp et al. (2004) §4.4 y §4.6 ─────────────────

        /// <summary>r<sub>Bx1</sub>: rigidez de la pérdida de F<sub>x</sub> con la deriva, ec. (24).</summary>
        public float RBx1;

        /// <summary>r<sub>Bx2</sub>: variación de esa rigidez con κ, ec. (24).</summary>
        public float RBx2;

        /// <summary>C<sub>xα</sub>: factor de forma de la pérdida de F<sub>x</sub> con la deriva, ec. (23).</summary>
        public float CxAlpha;

        /// <summary>r<sub>By1</sub>: rigidez de la pérdida de F<sub>y</sub> con κ, ec. (26).</summary>
        public float RBy1;

        /// <summary>r<sub>By2</sub>: variación de esa rigidez con la deriva, ec. (26).</summary>
        public float RBy2;

        /// <summary>r<sub>By3</sub>: deriva (rad) en la que esa rigidez es máxima, ec. (26).</summary>
        public float RBy3;

        /// <summary>C<sub>yκ</sub>: factor de forma de la pérdida de F<sub>y</sub> con κ, ec. (25).</summary>
        public float CyKappa;

        // ── Relajación lateral, Sharp et al. (2004) §4.8 y Pacejka (2006) §7.2 ──────

        /// <summary>
        /// Flexibilidad lateral de la carcasa a velocidad nula, a<sub>0</sub> (m/N). Es la inversa de la rigidez lateral
        /// C<sub>Fy</sub> a nivel del suelo. Con 0 no hay datos de relajación y se usa la deriva estacionaria.
        /// </summary>
        /// <remarks>
        /// Sharp et al. (2004), §4.8: σ = K<sub>yα</sub>·(a<sub>0</sub> + a<sub>1</sub>·V + a<sub>2</sub>·V²). Como
        /// σ = C<sub>Fα</sub>/C<sub>Fy</sub> (Pacejka, 2006, ec. 7.6), el paréntesis es la flexibilidad 1/C<sub>Fy</sub>.
        /// </remarks>
        public float CarcassCompliance0;

        /// <summary>Variación lineal de la flexibilidad lateral con la velocidad, a<sub>1</sub> (s/N).</summary>
        public float CarcassCompliance1;

        /// <summary>Variación cuadrática de la flexibilidad lateral con la velocidad, a<sub>2</sub> (s²/(m·N)).</summary>
        public float CarcassCompliance2;

        /// <summary>
        /// Amortiguamiento lateral a velocidad nula, k<sub>V,low0</sub> (N·s/m). Se desvanece hasta 0 en
        /// <see cref="MotorcycleTireRelaxation.LowSpeedThresholdMps"/> (Pacejka, 2006, ec. 7.26 y 8.128).
        /// </summary>
        public float LowSpeedDampingNsPerM;
    }
}
