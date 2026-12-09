using UnityEngine;

namespace Parozu.PacejkaPhysics.Unity
{
    /// <summary>
    /// Resultado de <see cref="TireContact.Solve"/>: punto de contacto, ejes del neumático y magnitudes geométricas.
    /// Todos los vectores están en coordenadas de mundo de Unity.
    /// </summary>
    public readonly struct TireContactState
    {
        /// <summary><c>true</c> si el neumático toca el suelo (deflexión &gt; 0).</summary>
        public readonly bool IsInContact;

        /// <summary>Punto de contacto G sobre el suelo, donde se aplican las fuerzas (Sharp et al., 2004, §3).</summary>
        public readonly Vector3 ContactPoint;

        /// <summary>
        /// Centro de corona C: punto del plano de la rueda en el centro de la sección del neumático, sobre G.
        /// Su velocidad es la que se usa para calcular κ y α (Sharp et al., 2004, §3).
        /// </summary>
        public readonly Vector3 CrownCenter;

        /// <summary>Eje x del neumático: hacia delante, sobre el suelo (unitario).</summary>
        public readonly Vector3 Forward;

        /// <summary>Eje y del neumático: hacia la derecha, sobre el suelo (unitario).</summary>
        public readonly Vector3 Right;

        /// <summary>Normal al suelo hacia arriba (unitario). El eje z del neumático es −<see cref="Normal"/>.</summary>
        public readonly Vector3 Normal;

        /// <summary>Camber γ (rad), positivo con la parte superior de la rueda inclinada a la derecha.</summary>
        public readonly float CamberAngleRad;

        /// <summary>Deflexión radial ρ (m), positiva al comprimir.</summary>
        public readonly float DeflectionM;

        /// <summary>Radio efectivo de rodadura r<sub>e</sub> (m), ver <see cref="MotorcycleTireContact.EffectiveRollingRadius"/>.</summary>
        public readonly float EffectiveRollingRadiusM;

        internal TireContactState(bool isInContact, Vector3 contactPoint, Vector3 crownCenter, Vector3 forward, Vector3 right,
            Vector3 normal, float camberAngleRad, float deflectionM, float effectiveRollingRadiusM)
        {
            IsInContact = isInContact;
            ContactPoint = contactPoint;
            CrownCenter = crownCenter;
            Forward = forward;
            Right = right;
            Normal = normal;
            CamberAngleRad = camberAngleRad;
            DeflectionM = deflectionM;
            EffectiveRollingRadiusM = effectiveRollingRadiusM;
        }

        /// <summary>
        /// Construye la entrada del modelo de neumático.
        /// </summary>
        /// <param name="crownCenterVelocity">Velocidad (mundo) del punto del chasis que coincide con <see cref="CrownCenter"/>,
        /// por ejemplo <c>rigidbody.GetPointVelocity(state.CrownCenter)</c>.</param>
        /// <param name="wheelAngularVelocityRadPerSec">Velocidad de giro Ω de la rueda (rad/s), positiva al rodar hacia delante.</param>
        /// <param name="normalLoadN">Carga normal F<sub>z</sub> (N).</param>
        /// <param name="surfaceFriction">Adherencia de la superficie.</param>
        public TireInput ToTireInput(Vector3 crownCenterVelocity, float wheelAngularVelocityRadPerSec, float normalLoadN, float surfaceFriction)
        {
            return new TireInput
            {
                NormalLoadN = IsInContact ? normalLoadN : 0f,
                ForwardSpeedMps = Vector3.Dot(crownCenterVelocity, Forward),
                LateralSpeedMps = Vector3.Dot(crownCenterVelocity, Right),
                WheelAngularVelocityRadPerSec = wheelAngularVelocityRadPerSec,
                EffectiveRadiusM = EffectiveRollingRadiusM,
                CamberAngleRad = CamberAngleRad,
                SurfaceFriction = surfaceFriction
            };
        }

        /// <summary>
        /// Fuerza total (mundo) que el suelo ejerce sobre la rueda: F<sub>x</sub>·x + F<sub>y</sub>·y + F<sub>z</sub>·normal.
        /// Se aplica en <see cref="ContactPoint"/>.
        /// </summary>
        public Vector3 ToWorldForce(in TireOutput output, float normalLoadN)
        {
            if (!IsInContact)
            {
                return Vector3.zero;
            }

            return Forward * output.LongitudinalForceN + Right * output.LateralForceN + Normal * normalLoadN;
        }

        /// <summary>
        /// Momento autoalineante (mundo) que el suelo ejerce sobre la rueda: M<sub>z</sub> alrededor de la normal al suelo.
        /// En Unity (levógiro) girar a la derecha es rotación positiva alrededor de "arriba", igual que M<sub>z</sub> &gt; 0
        /// en ejes del neumático, así que el vector es <see cref="Normal"/>·M<sub>z</sub> (ver <see cref="TireAxes.AngularToUnity"/>).
        /// </summary>
        /// <remarks>
        /// La resistencia a la rodadura (<see cref="TireOutput.RollingResistanceMomentNm"/>) no se incluye: actúa sobre el
        /// giro de la rueda y se suma a su ecuación de giro.
        /// </remarks>
        public Vector3 ToWorldAligningMoment(in TireOutput output)
        {
            return IsInContact ? Normal * output.AligningMomentNm : Vector3.zero;
        }
    }

    /// <summary>
    /// Geometría de contacto de un neumático de moto toroidal sobre un plano de suelo local.
    /// </summary>
    /// <remarks>
    /// Procedimiento de Sharp, Evangelou y Limebeer (2004), §3: la dirección radial de la rueda hacia el suelo se
    /// obtiene de la normal al suelo y el eje de la rueda; el centro de corona C está a R<sub>0</sub> − r<sub>c</sub>
    /// del centro de la rueda en esa dirección; el punto de contacto G está sobre el suelo, en la vertical de C, y la
    /// deflexión es ρ = r<sub>c</sub> − |CG|.
    /// </remarks>
    public static class TireContact
    {
        const float Epsilon = 1e-6f;

        /// <summary>
        /// Calcula el contacto del neumático con el plano de suelo que pasa por <paramref name="groundPoint"/>.
        /// </summary>
        /// <param name="wheelCenter">Centro de la rueda (mundo).</param>
        /// <param name="axleRight">Dirección del eje de la rueda hacia el lado derecho de la moto (mundo).</param>
        /// <param name="groundPoint">Un punto del suelo bajo la rueda, por ejemplo el de un raycast (mundo).</param>
        /// <param name="groundNormal">Normal al suelo hacia arriba (mundo).</param>
        /// <param name="geometry">Geometría del neumático.</param>
        public static TireContactState Solve(Vector3 wheelCenter, Vector3 axleRight, Vector3 groundPoint, Vector3 groundNormal, in MotorcycleTireGeometry geometry)
        {
            Vector3 n = groundNormal.normalized;
            Vector3 s = axleRight.normalized;

            // Dirección radial en el plano de la rueda, hacia el suelo: −n sin su componente según el eje.
            Vector3 radial = -n + Vector3.Dot(n, s) * s;
            float radialLength = radial.magnitude;
            if (radialLength < Epsilon)
            {
                return default; // eje de la rueda perpendicular al suelo: no hay contacto definido
            }

            radial /= radialLength;

            // Ejes del neumático sobre el suelo. En Unity (levógiro), adelante = Cross(derecha, arriba).
            Vector3 right = (s - Vector3.Dot(s, n) * n).normalized;
            Vector3 forward = Vector3.Cross(right, n);

            // Camber: sin γ = −s·n (parte superior inclinada hacia +derecha → γ > 0).
            float camber = Mathf.Asin(Mathf.Clamp(-Vector3.Dot(s, n), -1f, 1f));

            Vector3 crownCenter = wheelCenter + (geometry.UnloadedRadiusM - geometry.CrownRadiusM) * radial;
            float crownHeight = Vector3.Dot(crownCenter - groundPoint, n);
            float deflection = geometry.CrownRadiusM - crownHeight;
            Vector3 contactPoint = crownCenter - crownHeight * n;

            bool inContact = deflection > 0f;
            float effectiveRadius = MotorcycleTireContact.EffectiveRollingRadius(camber, deflection, geometry);

            return new TireContactState(inContact, contactPoint, crownCenter, forward, right, n, camber,
                inContact ? deflection : 0f, effectiveRadius);
        }
    }
}
