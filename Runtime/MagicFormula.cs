using System;

namespace Parozu.PacejkaPhysics
{
    [Serializable]
    public struct PacejkaCurveParams
    {
        public float B; // Rigidez
        public float C; // Forma
        public float D; // Valor pico (Coeficiente Pico)
        public float E; // Curvatura
        public float Sh; //Desplazamiento Horizontal
        public float Sv; // Desplazamiento Vertical
    }

    [Serializable]
    public struct CamberInfluenceParams
    {
        public float ShiftHorizontalPerRad; // S_hy_gamma: desplaza el angulo efectivo segun inclinacion/caida (rad)
        public float ShiftVerticalPerRad; // S_vy_gamma: empuje lateral (camber thrust) normalizado por Fz (1/rad)
        public float BaseShiftHorizontal; // S_hy0
        public float BaseShiftVertical; // S_vy0 (normalizado por Fz)
    }

    [Serializable]
    public struct LoadSensitivityParams
    {
        public float NominalLoadFz; // F_z0 (N): carga nominal de referencia
        public float LoadFactorSlope; // p_d: variacion no lineal del pico con respecto a dfz (suele ser <= 0)
    }

    public struct TireForceResult
    {
        public float LongitudinalFx; // Fuerza longitudinal final (N)
        public float LateralFy; // Fuerza lateral final (N)
    }

    public struct WheelSample2D
    {
        public float NormalLoadFz; // Carga normal Fz en la rueda (N)
        public float ForwardSpeed; // Velocidad longitudinal en el suelo (m/s)
        public float LateralSpeed; // Velocidad lateral en el suelo (m/s)
        public float WheelAngularVel; // Velocidad angular de la rueda (rad/s)
        public float WheelRadius; // Radio efectivo de la rueda (m)
        public float CamberAngleRad; // Angulo de inclinacion/caida gamma (rad)
        public float SurfaceFriction; // Multiplicador de adherencia mu de la superficie/compuesto
    }

    public struct TrikeWheelLayout
    {
        public float OffsetXFromCom; // Distancia longitudinal al centro de masas (+ delante, - detras) (m)
        public float OffsetYFromCom; // Distancia lateral al centro de masas (+ izquierda, - derecha) (m)
    }

    public static class MagicFormula
    {
        #region Calculos Generales
        // Evalua la Formula Magica para una entrada
        public static float Evaluate(float x, in PacejkaCurveParams p)
        {
            float xSh = x + p.Sh;
            float bx = p.B * xSh;
            float atanBx = MathF.Atan(bx);

            float inner = bx - p.E * (bx - atanBx);
            float y = p.D * MathF.Sin(p.C * MathF.Atan(inner));

            return y + p.Sv;
        }

        // Calcula el slip longitudinal κ (kappa)
        public static float ComputeLongitudinalSlip(float wheelAngularSpeedRadPerSec, float wheelRadius, float forwardSpeed, float minSpeed = 0.5f)
        {
            float wheelLinearSpeed = wheelAngularSpeedRadPerSec * wheelRadius;
            float denom = MathF.Max(MathF.Abs(forwardSpeed), minSpeed);
            return (wheelLinearSpeed - forwardSpeed) / denom;
        }

        // Calcula el angulo de deriva α (alpha) en radianes
        public static float ComputeSlipAngleRad(float lateralSpeed, float forwardSpeed, float minSpeed = 0.5f)
        {
            float denom = MathF.Max(MathF.Abs(forwardSpeed), minSpeed);
            return -MathF.Atan2(lateralSpeed, denom);
        }

        // Calcula el pico de fuerza D escalado por carga normal Fz, adherencia mu y no linealidad de carga
        public static float ComputeLoadScaledPeak(float normalLoadFz, float surfaceFriction, in LoadSensitivityParams loadParams)
        {
            float fz = MathF.Max(0f, normalLoadFz);
            float mu = MathF.Max(0f, surfaceFriction);
            float fz0 = MathF.Max(1e-3f, loadParams.NominalLoadFz);

            float dfz = (fz - fz0) / fz0;
            float loadMultiplier = MathF.Max(0.1f, 1f + loadParams.LoadFactorSlope * dfz);

            return mu * fz * loadMultiplier;
        }

        // Aplica el efecto de inclinacion/caida gamma (camber) sobre una curva lateral base
        public static float EvaluateLateralWithCamber(float slipAngleRad, float camberAngleRad, float normalLoadFz, in PacejkaCurveParams baseLateralParams, in CamberInfluenceParams camberParams)
        {
            float fz = MathF.Max(0f, normalLoadFz);

            float sh = baseLateralParams.Sh + camberParams.BaseShiftHorizontal + camberParams.ShiftHorizontalPerRad * camberAngleRad;
            float sv = baseLateralParams.Sv + fz * (camberParams.BaseShiftVertical + camberParams.ShiftVerticalPerRad * camberAngleRad);

            var shiftedParams = new PacejkaCurveParams
            {
                B = baseLateralParams.B,
                C = baseLateralParams.C,
                D = baseLateralParams.D,
                E = baseLateralParams.E,
                Sh = sh,
                Sv = sv
            };

            return Evaluate(slipAngleRad, shiftedParams);
        }

        // Limita/combina Fx y Fy dentro de un circulo o elipse de friccion (maxForce = mu * Fz)
        public static TireForceResult CombineForcesEllipse(float rawFx, float rawFy, float maxCombinedForce, float lateralScale = 1f)
        {
            float limit = MathF.Max(0f, maxCombinedForce);
            if (limit <= 1e-5f)
            {
                return new TireForceResult { LongitudinalFx = 0f, LateralFy = 0f };
            }

            float safeLatScale = MathF.Max(1e-4f, lateralScale);
            float normX = rawFx / limit;
            float normY = (rawFy / safeLatScale) / limit;
            float magnitudeSq = normX * normX + normY * normY;

            if (magnitudeSq > 1f)
            {
                float scale = 1f / MathF.Sqrt(magnitudeSq);
                return new TireForceResult
                {
                    LongitudinalFx = rawFx * scale,
                    LateralFy = rawFy * scale
                };
            }

            return new TireForceResult
            {
                LongitudinalFx = rawFx,
                LateralFy = rawFy
            };
        }
        #endregion

        #region Calculo para vehiculos de 1 RUEDA
        // Calcula la carga normal Fz en un vehiculo de una sola rueda
        public static float ComputeOneWheelNormalLoad(float massKg, float gravity, float verticalAccel, float aeroDownforce)
        {
            float fz = MathF.Max(0f, massKg) * (gravity + verticalAccel) + MathF.Max(0f, aeroDownforce);
            return MathF.Max(0f, fz);
        }

        // Evalua las fuerzas Fx y Fy para una rueda unica incluyendo inclinacion/caida
        public static TireForceResult EvaluateOneWheelTire(in WheelSample2D wheel, in PacejkaCurveParams longitudinalParams, in PacejkaCurveParams lateralParams, in CamberInfluenceParams camberParams, in LoadSensitivityParams loadParams)
        {
            float peak = ComputeLoadScaledPeak(wheel.NormalLoadFz, wheel.SurfaceFriction, loadParams);
            float kappa = ComputeLongitudinalSlip(wheel.WheelAngularVel, wheel.WheelRadius, wheel.ForwardSpeed);
            float alpha = ComputeSlipAngleRad(wheel.LateralSpeed, wheel.ForwardSpeed);

            var fxParams = longitudinalParams;
            fxParams.D = peak * longitudinalParams.D;

            var fyParams = lateralParams;
            fyParams.D = peak * lateralParams.D;

            float rawFx = Evaluate(kappa, fxParams);
            float rawFy = EvaluateLateralWithCamber(alpha, wheel.CamberAngleRad, wheel.NormalLoadFz, fyParams, camberParams);

            return CombineForcesEllipse(rawFx, rawFy, peak);
        }
        #endregion

        #region Calculo para vehiculos de 2 RUEDAS
        // Calcula la transferencia longitudinal de carga entre rueda delantera y trasera: ΔFz = (m * ax * h_cm) / L
        public static void ComputeTwoWheelLoadTransfer(float totalMassKg, float gravity, float longitudinalAccelAx, float comHeightH, float wheelbaseL, float staticFrontShare, out float frontNormalLoadFz, out float rearNormalLoadFz)
        {
            float safeWheelbase = MathF.Max(0.1f, wheelbaseL);
            float clampedFrontShare = Math.Clamp(staticFrontShare, 0.05f, 0.95f);

            float weight = MathF.Max(0f, totalMassKg) * gravity;
            float deltaFz = (MathF.Max(0f, totalMassKg) * longitudinalAccelAx * MathF.Max(0f, comHeightH)) / safeWheelbase;

            // Al frenar (ax < 0), deltaFz es negativo -> -deltaFz suma carga delante y resta detras
            frontNormalLoadFz = MathF.Max(0f, weight * clampedFrontShare - deltaFz);
            rearNormalLoadFz = MathF.Max(0f, weight * (1f - clampedFrontShare) + deltaFz);
        }

        // Evalua una rueda de 2 ruedas (donde la inclinacion/camber gamma tiene peso central)
        public static TireForceResult EvaluateTwoWheelTire(in WheelSample2D wheel, in PacejkaCurveParams longitudinalParams, in PacejkaCurveParams lateralParams, in CamberInfluenceParams camberParams, in LoadSensitivityParams loadParams)
        {
            float peak = ComputeLoadScaledPeak(wheel.NormalLoadFz, wheel.SurfaceFriction, loadParams);
            float kappa = ComputeLongitudinalSlip(wheel.WheelAngularVel, wheel.WheelRadius, wheel.ForwardSpeed);
            float alpha = ComputeSlipAngleRad(wheel.LateralSpeed, wheel.ForwardSpeed);

            var fxParams = longitudinalParams;
            fxParams.D = peak * longitudinalParams.D;

            var fyParams = lateralParams;
            fyParams.D = peak * lateralParams.D;

            float rawFx = Evaluate(kappa, fxParams);
            float rawFy = EvaluateLateralWithCamber(alpha, wheel.CamberAngleRad, wheel.NormalLoadFz, fyParams, camberParams);

            return CombineForcesEllipse(rawFx, rawFy, peak);
        }
        #endregion

        #region Calculo para vehiculos de 3 RUEDAS
        // Estima la carga normal Fz para cada una de las 3 ruedas segun su posicion (x, y) y aceleraciones (ax, ay)
        public static void ComputeThreeWheelNormalLoads(float totalMassKg, float gravity, float longitudinalAccelAx, float lateralAccelAy, float comHeightH, in TrikeWheelLayout wheel0, in TrikeWheelLayout wheel1, in TrikeWheelLayout wheel2, out float fz0, out float fz1, out float fz2)
        {
            // Aproximacion por reparto ponderado de momentos respecto al centro de masas (x_i, y_i)
            float m = MathF.Max(0f, totalMassKg);
            float h = MathF.Max(0f, comHeightH);
            float baseWeight = m * gravity;

            float[] wx = { wheel0.OffsetXFromCom, wheel1.OffsetXFromCom, wheel2.OffsetXFromCom };
            float[] wy = { wheel0.OffsetYFromCom, wheel1.OffsetYFromCom, wheel2.OffsetYFromCom };

            // Pesos base inversamente proporcionales a la distancia en X/Y (aproximacion estable para 3 apoyos)
            float[] rawShares = new float[3];
            float sumShares = 0f;

            for (int i = 0; i < 3; i++)
            {
                float xTerm = MathF.Max(0.1f, MathF.Abs(wx[i]));
                float yTerm = MathF.Max(0.1f, MathF.Abs(wy[i]));
                rawShares[i] = 1f / (xTerm + yTerm);
                sumShares += rawShares[i];
            }

            float[] fz = new float[3];
            float totalFz = 0f;

            for (int i = 0; i < 3; i++)
            {
                float share = rawShares[i] / sumShares;
                // Transferencia longitudinal por ax y lateral por ay
                float longTransfer = -(m * longitudinalAccelAx * h) * (wx[i] / MathF.Max(0.25f, MathF.Abs(wx[i]) + 0.5f)) * share;
                float latTransfer = -(m * lateralAccelAy * h) * (wy[i] / MathF.Max(0.25f, MathF.Abs(wy[i]) + 0.5f)) * share;

                fz[i] = MathF.Max(0f, baseWeight * share + longTransfer + latTransfer);
                totalFz += fz[i];
            }

            // Reajusta ligeramente si alguna rueda se descargo por completo para conservar la suma total de carga vertical
            if (totalFz > 1e-4f && MathF.Abs(totalFz - baseWeight) > 1e-3f)
            {
                float correction = baseWeight / totalFz;
                fz[0] *= correction;
                fz[1] *= correction;
                fz[2] *= correction;
            }

            fz0 = fz[0];
            fz1 = fz[1];
            fz2 = fz[2];
        }

        // Evalua una rueda de 3 ruedas (admite camber tanto en modelos inclinables como en caida fija)
        public static TireForceResult EvaluateThreeWheelTire(in WheelSample2D wheel, in PacejkaCurveParams longitudinalParams, in PacejkaCurveParams lateralParams, in CamberInfluenceParams camberParams, in LoadSensitivityParams loadParams)
        {
            float peak = ComputeLoadScaledPeak(wheel.NormalLoadFz, wheel.SurfaceFriction, loadParams);
            float kappa = ComputeLongitudinalSlip(wheel.WheelAngularVel, wheel.WheelRadius, wheel.ForwardSpeed);
            float alpha = ComputeSlipAngleRad(wheel.LateralSpeed, wheel.ForwardSpeed);

            var fxParams = longitudinalParams;
            fxParams.D = peak * longitudinalParams.D;

            var fyParams = lateralParams;
            fyParams.D = peak * lateralParams.D;

            float rawFx = Evaluate(kappa, fxParams);
            float rawFy = EvaluateLateralWithCamber(alpha, wheel.CamberAngleRad, wheel.NormalLoadFz, fyParams, camberParams);

            return CombineForcesEllipse(rawFx, rawFy, peak);
        }
        #endregion

        #region Calculo para vehiculos de 4 RUEDAS o mas
        // Calcula transferencia longitudinal y lateral por eje (delantero/trasero e izquierda/derecha)
        public static void ComputeFourWheelAxleLoads(float totalMassKg, float gravity, float longitudinalAccelAx, float lateralAccelAy, float comHeightH, float wheelbaseL, float frontTrackWidthTf, float rearTrackWidthTr, float staticFrontShare, float frontRollStiffnessShare, out float frontLeftFz, out float frontRightFz, out float rearLeftFz, out float rearRightFz)
        {
            float m = MathF.Max(0f, totalMassKg);
            float h = MathF.Max(0f, comHeightH);
            float l = MathF.Max(0.1f, wheelbaseL);
            float tf = MathF.Max(0.1f, frontTrackWidthTf);
            float tr = MathF.Max(0.1f, rearTrackWidthTr);
            float frontShare = Math.Clamp(staticFrontShare, 0.05f, 0.95f);
            float rollShare = Math.Clamp(frontRollStiffnessShare, 0f, 1f);

            float weight = m * gravity;
            float deltaLong = (m * longitudinalAccelAx * h) / l;

            float frontAxleFz = MathF.Max(0f, weight * frontShare - deltaLong);
            float rearAxleFz = MathF.Max(0f, weight * (1f - frontShare) + deltaLong);

            // Transferencia lateral total y reparto entre eje delantero y trasero
            float totalLatTransfer = (m * lateralAccelAy * h);
            float deltaLatFront = (totalLatTransfer * rollShare) / tf;
            float deltaLatRear = (totalLatTransfer * (1f - rollShare)) / tr;

            // Convencion: ay > 0 hacia izquierda -> descarga izquierda (-), carga derecha (+)
            frontLeftFz = MathF.Max(0f, 0.5f * frontAxleFz - deltaLatFront);
            frontRightFz = MathF.Max(0f, 0.5f * frontAxleFz + deltaLatFront);
            rearLeftFz = MathF.Max(0f, 0.5f * rearAxleFz - deltaLatRear);
            rearRightFz = MathF.Max(0f, 0.5f * rearAxleFz + deltaLatRear);
        }

        // Evalua una rueda de un vehiculo de 4 o mas ruedas (priorizando deriva alpha y caida/camber de rueda)
        public static TireForceResult EvaluateMultiWheelTire(in WheelSample2D wheel, in PacejkaCurveParams longitudinalParams, in PacejkaCurveParams lateralParams, in CamberInfluenceParams camberParams, in LoadSensitivityParams loadParams)
        {
            float peak = ComputeLoadScaledPeak(wheel.NormalLoadFz, wheel.SurfaceFriction, loadParams);
            float kappa = ComputeLongitudinalSlip(wheel.WheelAngularVel, wheel.WheelRadius, wheel.ForwardSpeed);
            float alpha = ComputeSlipAngleRad(wheel.LateralSpeed, wheel.ForwardSpeed);

            var fxParams = longitudinalParams;
            fxParams.D = peak * longitudinalParams.D;

            var fyParams = lateralParams;
            fyParams.D = peak * lateralParams.D;

            float rawFx = Evaluate(kappa, fxParams);
            float rawFy = EvaluateLateralWithCamber(alpha, wheel.CamberAngleRad, wheel.NormalLoadFz, fyParams, camberParams);

            return CombineForcesEllipse(rawFx, rawFy, peak);
        }
        #endregion
    }
}