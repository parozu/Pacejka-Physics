using System;

namespace Parozu.PacejkaPhysics
{
    /// <summary>
    /// Coeficientes de la Fórmula Mágica para neumáticos de moto en deslizamiento puro.
    /// </summary>
    /// <remarks>
    /// <para>
    /// Formulación de Sharp, Evangelou y Limebeer (2004), §4.1–4.2, ec. (1)–(13): versión simétrica
    /// (sin desplazamientos S_H ni S_V) de Pacejka (2006), §11.6.1, ec. 11.E9–11.E32.
    /// Los nombres siguen la notación del artículo (p<sub>Dx1</sub> → <c>PDx1</c>…).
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
    }
}
