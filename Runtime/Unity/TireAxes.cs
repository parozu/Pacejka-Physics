using UnityEngine;

namespace Parozu.PacejkaPhysics.Unity
{
    /// <summary>
    /// Conversión entre los ejes locales de una rueda en Unity y los ejes de contacto del neumático
    /// "SAE adaptada" de Pacejka (2006), Apéndice 1.
    /// </summary>
    /// <remarks>
    /// <para>
    /// Se asume un sistema local de Unity alineado con el contacto: <b>+z</b> hacia delante a lo largo del suelo,
    /// <b>+x</b> hacia la derecha a lo largo del suelo y <b>+y</b> a lo largo de la normal al suelo (hacia arriba).
    /// </para>
    /// <para>
    /// Unity es levógiro (mano izquierda) y los ejes del neumático son dextrógiros (mano derecha).
    /// Los vectores normales (posición, velocidad, fuerza) se convierten reordenando componentes:
    /// (x, y, z)<sub>neumático</sub> = (z, x, −y)<sub>Unity</sub>.
    /// Los vectores angulares (velocidad angular, momentos) cambian además de signo,
    /// porque la regla de la mano usada para definir su sentido es distinta en cada sistema.
    /// </para>
    /// </remarks>
    public static class TireAxes
    {
        /// <summary>Convierte un vector normal (velocidad, fuerza, posición) de ejes Unity a ejes del neumático.</summary>
        public static TireVector FromUnity(Vector3 unityVector)
        {
            return new TireVector(unityVector.z, unityVector.x, -unityVector.y);
        }

        /// <summary>Convierte un vector normal (velocidad, fuerza, posición) de ejes del neumático a ejes Unity.</summary>
        public static Vector3 ToUnity(TireVector tireVector)
        {
            return new Vector3(tireVector.Y, -tireVector.Z, tireVector.X);
        }

        /// <summary>Convierte un vector angular (velocidad angular, momento) de ejes Unity a ejes del neumático.</summary>
        public static TireVector AngularFromUnity(Vector3 unityAngular)
        {
            return new TireVector(-unityAngular.z, -unityAngular.x, unityAngular.y);
        }

        /// <summary>Convierte un vector angular (velocidad angular, momento) de ejes del neumático a ejes Unity.</summary>
        public static Vector3 AngularToUnity(TireVector tireAngular)
        {
            return new Vector3(-tireAngular.Y, tireAngular.Z, -tireAngular.X);
        }
    }
}
