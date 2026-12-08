using UnityEngine;

namespace Parozu.PacejkaPhysics.Unity
{
    /// <summary>
    /// Asset con los coeficientes de un neumático de moto (<see cref="MotorcycleTireModel"/>).
    /// Se crea desde <i>Create → Pacejka Physics → Motorcycle Tire</i> y se puede cargar un juego publicado
    /// desde el menú contextual del Inspector (⋮).
    /// </summary>
    [CreateAssetMenu(fileName = "MotorcycleTire", menuName = "Pacejka Physics/Motorcycle Tire", order = 1)]
    public sealed class MotorcycleTireAsset : ScriptableObject
    {
        [SerializeField, Tooltip("Coeficientes de la Fórmula Mágica de moto.")]
        MotorcycleTireCoefficients coefficients = MotorcycleTirePresets.Rear180_55;

        [SerializeField, TextArea(2, 6), Tooltip("Fuente de los valores.")]
        string source = RearSource;

        const string FrontSource = "Sharp, Evangelou y Limebeer (2004), Multibody System Dynamics 12, 251–283. Neumático 120/70 ZR17: tabla II y §4.5.";
        const string RearSource = "Sharp, Evangelou y Limebeer (2004), Multibody System Dynamics 12, 251–283. Neumático 180/55 ZR17: tabla II y §4.5.";
        const string ReferenceSource = "Sharp, Evangelou y Limebeer (2004), Multibody System Dynamics 12, 251–283. Neumático 160/70 ZR17: tablas I y II.";

        /// <summary>Coeficientes del neumático.</summary>
        public MotorcycleTireCoefficients Coefficients => coefficients;

        /// <summary>Fuente bibliográfica de los valores.</summary>
        public string Source => source;

        [ContextMenu("Cargar preset: delantero 120/70 ZR17")]
        void LoadFront() => Load(MotorcycleTirePresets.Front120_70, FrontSource);

        [ContextMenu("Cargar preset: trasero 180/55 ZR17")]
        void LoadRear() => Load(MotorcycleTirePresets.Rear180_55, RearSource);

        [ContextMenu("Cargar preset: referencia 160/70 ZR17")]
        void LoadReference() => Load(MotorcycleTirePresets.Reference160_70, ReferenceSource);

        void Load(MotorcycleTireCoefficients preset, string presetSource)
        {
            coefficients = preset;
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

            if (coefficients.EGamma >= 1f)
                Debug.LogWarning($"{name}: Eγ debe ser menor que 1.", this);
        }
    }
}
