namespace Parozu.PacejkaPhysics
{
    /// <summary>
    /// Vector expresado en los ejes de contacto del neumático "SAE adaptada":
    /// <see cref="X"/> hacia delante, <see cref="Y"/> hacia la derecha y <see cref="Z"/> hacia abajo
    /// (sistema dextrógiro, Pacejka, 2006, Apéndice 1).
    /// </summary>
    /// <remarks>
    /// Para vectores angulares (velocidad angular, momentos) los signos siguen la regla de la mano derecha
    /// en estos ejes: rotación positiva alrededor de X = inclinarse a la derecha; alrededor de Z = girar a la derecha.
    /// </remarks>
    public readonly struct TireVector
    {
        /// <summary>Componente hacia delante.</summary>
        public readonly float X;

        /// <summary>Componente hacia la derecha.</summary>
        public readonly float Y;

        /// <summary>Componente hacia abajo.</summary>
        public readonly float Z;

        /// <summary>Crea un vector en ejes del neumático.</summary>
        public TireVector(float x, float y, float z)
        {
            X = x;
            Y = y;
            Z = z;
        }

        /// <inheritdoc/>
        public override string ToString() => $"({X:0.###}, {Y:0.###}, {Z:0.###})";
    }
}
