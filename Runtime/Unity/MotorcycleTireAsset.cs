using UnityEngine;

namespace Parozu.PacejkaPhysics.Unity
{
    /// <summary>
    /// Asset con los coeficientes (<see cref="MotorcycleTireModel"/>) y la geometría (<see cref="TireContact"/>) de un neumático de moto.
    /// Se crea desde <i>Create → Pacejka Physics → Motorcycle Tire</i> y se puede cargar un juego publicado
    /// desde el menú contextual del Inspector (⋮).
    /// </summary>
    [CreateAssetMenu(fileName = "MotorcycleTire", menuName = "Pacejka Physics/Motorcycle Tire", order = 1)]
    public sealed class MotorcycleTireAsset : ScriptableObject
    {
        [SerializeField, Tooltip("Coeficientes de la Fórmula Mágica de moto.")]
        MotorcycleTireCoefficients coefficients = MotorcycleTirePresets.Rear180_55;

        [SerializeField, Tooltip("Geometría y rigidez radial del neumático (modelo toroidal).")]
        MotorcycleTireGeometry geometry = MotorcycleTirePresets.Rear180_55Geometry;

        [SerializeField, TextArea(2, 6), Tooltip("Fuente de los valores.")]
        string source = RearSource;

        const string FrontSource = "Sharp, Evangelou y Limebeer (2004), Multibody System Dynamics 12, 251–283. Neumático 120/70 ZR17: tabla II y §4.5. Geometría: r_c (§4.3), k_z (tabla A.V); R0 por designación del neumático.";
        const string RearSource = "Sharp, Evangelou y Limebeer (2004), Multibody System Dynamics 12, 251–283. Neumático 180/55 ZR17: tabla II y §4.5. Geometría: r_c (§4.3), k_z (tabla A.V); R0 por designación del neumático.";
        const string ReferenceSource = "Sharp, Evangelou y Limebeer (2004), Multibody System Dynamics 12, 251–283. Neumático 160/70 ZR17: tablas I y II.";

        /// <summary>Coeficientes del neumático.</summary>
        public MotorcycleTireCoefficients Coefficients => coefficients;

        /// <summary>Geometría y rigidez radial del neumático.</summary>
        public MotorcycleTireGeometry Geometry => geometry;

        /// <summary>Fuente bibliográfica de los valores.</summary>
        public string Source => source;

        [ContextMenu("Cargar preset: delantero 120/70 ZR17")]
        void LoadFront() => Load(MotorcycleTirePresets.Front120_70, MotorcycleTirePresets.Front120_70Geometry, FrontSource);

        [ContextMenu("Cargar preset: trasero 180/55 ZR17")]
        void LoadRear() => Load(MotorcycleTirePresets.Rear180_55, MotorcycleTirePresets.Rear180_55Geometry, RearSource);

        [ContextMenu("Cargar preset: referencia 160/70 ZR17")]
        void LoadReference() => Load(MotorcycleTirePresets.Reference160_70, geometry, ReferenceSource);

        void Load(MotorcycleTireCoefficients preset, MotorcycleTireGeometry presetGeometry, string presetSource)
        {
            coefficients = preset;
            geometry = presetGeometry;
            source = presetSource;
#if UNITY_EDITOR
            UnityEditor.EditorUtility.SetDirty(this);
#endif
        }

        void OnValidate()
        {
            if (coefficients.NominalLoadN <= 0f)
                Debug.LogWarning($"{name}: NominalLoadN debe ser mayor que 0.", this);

            if (coefficients.Cy + coefficients.CGamma >= 2f)
                Debug.LogWarning($"{name}: Cy + Cγ debe ser menor que 2 (Sharp et al., 2004, §4.2).", this);

            if (geometry.CrownRadiusM <= 0f || geometry.CrownRadiusM >= geometry.UnloadedRadiusM)
                Debug.LogWarning($"{name}: el radio de corona debe estar entre 0 y el radio libre.", this);

            if (coefficients.EGamma >= 1f)
                Debug.LogWarning($"{name}: Eγ debe ser menor que 1.", this);
        }
    }
}
