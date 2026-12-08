using UnityEngine;

namespace Parozu.PacejkaPhysics.Unity
{
    /// <summary>
    /// Asset de Unity que guarda un juego de parámetros de neumático (por ejemplo, "MotoGP delantero").
    /// Se crea desde <i>Create → Pacejka Physics → Tire Parameters</i>.
    /// </summary>
    [CreateAssetMenu(fileName = "TireParameters", menuName = "Pacejka Physics/Tire Parameters", order = 0)]
    public sealed class TireParametersAsset : ScriptableObject
    {
        [SerializeField, Tooltip("Parámetros de la Fórmula Mágica de este neumático.")]
        TireParameters parameters = Defaults;

        [SerializeField, TextArea(2, 6), Tooltip("Fuente de los valores: libro, tabla, página, medición...")]
        string source = "";

        /// <summary>Parámetros del neumático, listos para pasar a <see cref="MagicFormula.EvaluateTire"/>.</summary>
        public TireParameters Parameters => parameters;

        /// <summary>Fuente bibliográfica o experimental de los valores.</summary>
        public string Source => source;

        /// <summary>
        /// Valores genéricos de partida. No proceden de ningún neumático real: sustitúyelos por datos con fuente.
        /// </summary>
        public static TireParameters Defaults => new TireParameters
        {
            Longitudinal = new PacejkaCurveParams { B = 10f, C = 1.65f, D = 1f, E = 0f },
            Lateral = new PacejkaCurveParams { B = 8f, C = 1.3f, D = 1f, E = 0f },
            Camber = new CamberInfluenceParams(),
            LoadSensitivity = new LoadSensitivityParams { NominalLoadN = 1000f, PeakLoadSlope = 0f }
        };

        void OnValidate()
        {
            if (parameters.LoadSensitivity.NominalLoadN <= 0f)
            {
                Debug.LogWarning($"{name}: NominalLoadN debe ser mayor que 0.", this);
            }

            if (parameters.Longitudinal.D < 0f || parameters.Lateral.D < 0f)
            {
                Debug.LogWarning($"{name}: los factores de pico D no pueden ser negativos.", this);
            }

            if (parameters.Longitudinal.E > 1f || parameters.Lateral.E > 1f)
            {
                Debug.LogWarning($"{name}: el factor de curvatura E debe ser ≤ 1.", this);
            }
        }
    }
}
