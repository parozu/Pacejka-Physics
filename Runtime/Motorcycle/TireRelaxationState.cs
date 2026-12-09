namespace Parozu.PacejkaPhysics
{
    /// <summary>
    /// Estado de la relajación lateral de un neumático: la deflexión lateral de la carcasa a nivel del suelo.
    /// Cada rueda guarda el suyo entre pasos y lo pasa por referencia a
    /// <see cref="MotorcycleTireModel.EvaluateTire(in TireInput, in MotorcycleTireCoefficients, ref TireRelaxationState, float)"/>.
    /// </summary>
    /// <remarks>
    /// Modelo de un punto de contacto de Pacejka (2006), §7.2.1 y Fig. 7.1: el punto de contacto está unido a la llanta
    /// por un muelle lateral de rigidez C<sub>Fy</sub>; su deflexión v<sub>α</sub> sigue la ec. 7.7 y el ángulo de deriva
    /// transitorio es tan α′ = v<sub>α</sub>/σ<sub>α</sub>. El valor por defecto (deflexión nula) es el de un neumático sin cargar.
    /// </remarks>
    public struct TireRelaxationState
    {
        /// <summary>
        /// Deflexión lateral de la carcasa v<sub>α</sub> (m), positiva cuando el punto de contacto queda a la derecha
        /// de la llanta. Con el neumático en reposo, la fuerza lateral es ≈ C<sub>Fy</sub>·v<sub>α</sub>.
        /// </summary>
        public float LateralDeflectionM { get; internal set; }

        /// <summary>Ángulo de deriva transitorio α′ (rad) del último paso: el que usa la Fórmula Mágica.</summary>
        public float TransientSlipAngleRad { get; internal set; }

        /// <summary>Longitud de relajación σ<sub>α</sub> (m) del último paso.</summary>
        public float RelaxationLengthM { get; internal set; }

        /// <summary>
        /// <c>true</c> si en el último paso el limitador de baja velocidad (Pacejka, 2006, ec. 7.25) ha congelado la deflexión.
        /// </summary>
        public bool IsDeflectionLimited { get; internal set; }

        /// <summary>Crea un estado con una deflexión inicial (m), por ejemplo para empezar con el neumático ya cargado.</summary>
        public TireRelaxationState(float lateralDeflectionM)
        {
            LateralDeflectionM = lateralDeflectionM;
            TransientSlipAngleRad = 0f;
            RelaxationLengthM = 0f;
            IsDeflectionLimited = false;
        }

        /// <summary>Vuelve al estado sin deflexión.</summary>
        public void Reset() => this = default;
    }
}
