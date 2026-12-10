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

        const string FrontSource = "Sharp, Evangelou y Limebeer (2004), Multibody System Dynamics 12, 251–283. Neumático 120/70 ZR17: tablas II y III y §4.5. Geometría: r_c (§4.3), k_z (tabla A.V); R0 por designación del neumático. Resistencia a la rodadura: forma de Pacejka (2006, ec. 9.231) ajustada a Cooper (Cossalter, 2006, §2.3) a 1,80 bar, 0–165 km/h. Deslizamiento combinado: Sharp et al. (2004), §4.4 y §4.6. Relajación: Sharp et al. (2004), §4.8; amortiguamiento de baja velocidad: Pacejka (2006), ec. 7.26 y tabla 8.4.";
        const string RearSource = "Sharp, Evangelou y Limebeer (2004), Multibody System Dynamics 12, 251–283. Neumático 180/55 ZR17: tablas II y III y §4.5. Geometría: r_c (§4.3), k_z (tabla A.V); R0 por designación del neumático. Resistencia a la rodadura: forma de Pacejka (2006, ec. 9.231) ajustada a Cooper (Cossalter, 2006, §2.3) a 1,68 bar, 0–165 km/h. Deslizamiento combinado: Sharp et al. (2004), §4.4 y §4.6. Relajación: Sharp et al. (2004), §4.8; amortiguamiento de baja velocidad: Pacejka (2006), ec. 7.26 y tabla 8.4.";
        const string ReferenceSource = "Sharp, Evangelou y Limebeer (2004), Multibody System Dynamics 12, 251–283. Neumático 160/70 ZR17: tablas I, II y III. Mz válido solo hasta ≈ 2,3 kN (probable errata en q_Ez). Deslizamiento combinado: Sharp et al. (2004), §4.4. Sin resistencia a la rodadura ni relajación.";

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

            if (coefficients.QCz1 <= 0f || coefficients.AligningMomentReferenceRadiusM <= 0f)
                Debug.LogWarning($"{name}: faltan los coeficientes del momento autoalineante (Ct y R0). Si el asset es anterior a la v0.6.0, vuelve a cargar su preset.", this);

            if (coefficients.RBx1 <= 0f || coefficients.RBy1 <= 0f)
                Debug.LogWarning($"{name}: sin coeficientes de deslizamiento combinado (rBx1/rBy1 = 0); las fuerzas no se reducen al combinar frenada y deriva. Si el asset es anterior a la v0.8.0, vuelve a cargar su preset.", this);

            if (coefficients.CarcassCompliance0 <= 0f)
                Debug.LogWarning($"{name}: sin datos de relajación (a0 = 0); con estado de relajación se usa la deriva estacionaria. Si el asset es anterior a la v0.7.0, vuelve a cargar su preset.", this);

            if (coefficients.QSy4 > 0f && coefficients.RollingResistanceMaxSpeedMps <= 0f)
                Debug.LogWarning($"{name}: la resistencia a la rodadura se extrapola sin límite por encima del ajuste (RollingResistanceMaxSpeedMps = 0). Si el asset es anterior a la v0.8.1, vuelve a cargar su preset.", this);

            if (coefficients.ReferenceSpeedMps <= 0f)
                Debug.LogWarning($"{name}: la velocidad de referencia de la resistencia a la rodadura debe ser mayor que 0.", this);
        }
    }
}
