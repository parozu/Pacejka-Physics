# Pacejka Physics (`com.parozu.pacejkaphysics`)

Paquete de física de neumáticos basado en la **Fórmula Mágica de Pacejka** para Unity 6. El núcleo matemático es C# puro, sin `MonoBehaviour`, para que se pueda usar tanto en simulaciones deterministas como en entornos de entrenamiento con ML-Agents.

> Estado: **v0.6.0**. El objetivo del paquete es modelar neumáticos de moto (Pacejka, 2006, cap. 11).

## Instalación
 
En `Packages/manifest.json` de tu proyecto:
 
```json
"com.parozu.pacejkaphysics": "https://github.com/parozu/Pacejka-Physics.git#v0.6.0"
```


## Uso: neumático de moto (recomendado)

```csharp
using Parozu.PacejkaPhysics;

MotorcycleTireCoefficients rearTire = MotorcycleTirePresets.Rear180_55;   // Sharp et al. (2004)

TireInput input = new TireInput
{
    NormalLoadN = 1600f,
    ForwardSpeedMps = 40f,
    LateralSpeedMps = 0.3f,
    WheelAngularVelocityRadPerSec = 40f / 0.32f,
    EffectiveRadiusM = 0.32f,
    CamberAngleRad = 0.7f,      // ≈ 40° inclinada a la derecha
    SurfaceFriction = 1f        // λμ: 1 = superficie de ensayo
};

TireOutput output = MotorcycleTireModel.EvaluateTire(input, rearTire);
// output.AligningMomentNm: momento autoalineante Mz
// output.RollingResistanceMomentNm: resistencia a la rodadura, se suma a la ecuación de giro de la rueda
```

Con relajación lateral (v0.7.0), cada rueda guarda su estado y lo avanza una vez por paso de física:

```csharp
TireRelaxationState rearRelaxation;   // campo de la rueda; empieza sin deflexión

// En FixedUpdate:
TireOutput output = MotorcycleTireModel.EvaluateTire(input, rearTire, ref rearRelaxation, Time.fixedDeltaTime);
// output.SlipAngleRad es la deriva transitoria α′; rearRelaxation.LateralDeflectionM, la deflexión de la carcasa
```

Ecuaciones, coeficientes y validación: [`Documentation~/MotorcycleTireModel.md`](Documentation~/MotorcycleTireModel.md).

### Contacto con el suelo (Unity)

```csharp
using Parozu.PacejkaPhysics.Unity;

MotorcycleTireGeometry geometry = MotorcycleTirePresets.Rear180_55Geometry;

// En FixedUpdate, con un raycast hacia el suelo bajo la rueda:
TireContactState contact = TireContact.Solve(wheelCenter, axleRight, hit.point, hit.normal, geometry);
if (contact.IsInContact)
{
    float fz = MotorcycleTireContact.NormalLoad(contact.DeflectionM, deflectionRate, geometry);
    TireInput input = contact.ToTireInput(body.GetPointVelocity(contact.CrownCenter), wheelSpin, fz, 1f);
    TireOutput output = MotorcycleTireModel.EvaluateTire(input, rearTire, ref rearRelaxation, Time.fixedDeltaTime);
    body.AddForceAtPosition(contact.ToWorldForce(output, fz), contact.ContactPoint);
    body.AddTorque(contact.ToWorldAligningMoment(output));
    // Giro de la rueda: I·dΩ/dt = T_motor − T_freno − Fx·Re + output.RollingResistanceMomentNm
}
```

Modelo toroidal, fórmulas y fuentes: [`Documentation~/ContactGeometry.md`](Documentation~/ContactGeometry.md).

## Uso: modelo genérico B-C-D-E

```csharp
using Parozu.PacejkaPhysics;

// Una vez: parámetros del neumático
TireParameters rearTire = new TireParameters
{
    Longitudinal    = new PacejkaCurveParams { B = 10f, C = 1.5f, D = 1f, E = 0.2f },
    Lateral         = new PacejkaCurveParams { B = 8f,  C = 1.3f, D = 1f, E = 0.1f },
    Camber          = new CamberInfluenceParams { ShiftVerticalPerRad = 0.35f },
    LoadSensitivity = new LoadSensitivityParams { NominalLoadN = 1200f, PeakLoadSlope = -0.08f }
};

// En cada FixedUpdate: estado de la rueda -> fuerzas
TireInput input = new TireInput
{
    NormalLoadN = 1300f,
    ForwardSpeedMps = 25f,
    LateralSpeedMps = 0.4f,
    WheelAngularVelocityRadPerSec = 82f,
    EffectiveRadiusM = 0.31f,
    CamberAngleRad = 0.6f,
    SurfaceFriction = 1f
};

TireOutput output = MagicFormula.EvaluateTire(input, rearTire);
// output.LongitudinalForceN, output.LateralForceN, output.LongitudinalSlip,
// output.SlipAngleRad, output.IsSaturated
```

## API pública (v0.8.0)

| Miembro | Para qué sirve |
|---|---|
| `MotorcycleTireModel.EvaluateTire` | Fuerzas y momentos de un neumático de moto (deslizamiento combinado con camber grande); con `ref TireRelaxationState`, con relajación lateral |
| `MotorcycleTireModel.LongitudinalForceCombined` / `LateralForceCombined` / `AligningMomentCombined` | F<sub>x</sub>, F<sub>y</sub> y M<sub>z</sub> en deslizamiento combinado (κ y α a la vez) |
| `MotorcycleTireModel.LongitudinalWeight` / `LateralWeight` | Funciones de pérdida G<sub>xα</sub> y G<sub>yκ</sub> |
| `MotorcycleTireModel.LongitudinalSlipStiffness` | Rigidez longitudinal K<sub>xκ</sub>(F<sub>z</sub>) |
| `MotorcycleTireModel.CorneringStiffness` | Rigidez de deriva K<sub>yα</sub>(F<sub>z</sub>, γ) |
| `TireRelaxationState` | Estado de relajación de una rueda: deflexión lateral de la carcasa y α′ |
| `MotorcycleTireRelaxation` | Longitud de relajación σ(F<sub>z</sub>, γ, V), rigidez lateral de la carcasa, amortiguamiento de baja velocidad y paso del estado |
| `MotorcycleTireModel.LongitudinalForcePureSlip` / `LateralForcePureSlip` | Fx₀(κ) y Fy₀(α, γ), para dibujar curvas |
| `MotorcycleTireModel.AligningMomentPureSlip` | Momento autoalineante Mz₀(α, γ) |
| `MotorcycleTireModel.RollingResistanceCoefficient` / `RollingResistanceMoment` | Resistencia a la rodadura f<sub>r</sub>(V) y M<sub>y</sub> |
| `MotorcycleTireCoefficients` / `MotorcycleTirePresets` | Coeficientes y juegos publicados (120/70, 180/55, 160/70) |
| `MotorcycleTireGeometry` / `MotorcycleTireContact` | Geometría toroidal: carga normal, radio efectivo, altura y desplazamiento del contacto |
| `Unity.TireContact` / `Unity.TireContactState` | Contacto del neumático con el suelo en coordenadas de Unity; fuerza y momento autoalineante en el mundo |
| `Unity.MotorcycleTireAsset` | `ScriptableObject` con coeficientes de moto y menú para cargar presets |
| `MagicFormula.EvaluateTire` | Calcula Fx y Fy de un neumático a partir de `TireInput` y `TireParameters` |
| `MagicFormula.Evaluate` | Evalúa una curva de la Fórmula Mágica (útil para dibujar curvas) |
| `MagicFormula.ComputeLongitudinalSlip` | Deslizamiento longitudinal κ |
| `MagicFormula.ComputeSlipAngleRad` | Ángulo de deriva α |
| `MagicFormula.DefaultMinSpeedMps` | Velocidad mínima usada en κ y α cerca del reposo |
| `TireInput` / `TireOutput` / `TireParameters` | Entrada, salida y parámetros de un neumático |
| `PacejkaCurveParams`, `CamberInfluenceParams`, `LoadSensitivityParams` | Bloques de parámetros |
| `TireVector` | Vector en ejes del neumático (x delante, y derecha, z abajo) |
| `Unity.TireAxes` | Conversión entre ejes Unity y ejes del neumático |
| `Unity.TireParametersAsset` | `ScriptableObject` con un juego de parámetros y su fuente |

### Convención de ejes y signos
"SAE adaptada" de Pacejka (2006), Apéndice 1: **x delante, y derecha, z abajo**.
- κ > 0 al traccionar, < 0 al frenar, −1 con la rueda bloqueada.
- Derrape a la derecha (Vy > 0) ⇒ α < 0 ⇒ Fy < 0 (la fuerza se opone al derrape).
- Inclinación a la derecha ⇒ γ > 0 ⇒ empuje lateral hacia la derecha.
- Mz > 0 gira la rueda a la derecha; con α > 0 es negativo (se opone a la deriva).
- M<sub>y</sub> lleva el signo de Ω y siempre la frena.

Detalle completo y relación con los ejes de Unity en [`Documentation~/Conventions.md`](Documentation~/Conventions.md).

### Reglas de validación
- `NormalLoadN ≤ 0`: rueda en el aire. Fuerzas y momentos a 0; κ y α se calculan igualmente.
- `EffectiveRadiusM ≤ 0`: entrada inválida. Todo a 0.
- `SurfaceFriction < 0`: se trata como 0.
- Velocidad de avance cercana a 0: κ usa `DefaultMinSpeedMps` (2 m/s) como denominador, por estabilidad numérica. α también en el modelo estacionario; con relajación no hace falta y el neumático parado se comporta como un muelle lateral.

## Estructura
 
```text
Pacejka-Physics/
├── package.json
├── README.md
├── CHANGELOG.md
├── LICENSE.md
├── Documentation~/  Documentación técnica (Unity no la importa)
├── Runtime/        Parozu.PacejkaPhysics (núcleo, C# puro)
│   ├── Motorcycle/ Modelo de neumático de moto
│   └── Unity/      Parozu.PacejkaPhysics.Unity (integración con Unity)
├── Editor/         Parozu.PacejkaPhysics.Editor (herramientas de editor)
└── Tests/
    └── EditMode/   Parozu.PacejkaPhysics.Tests.EditMode
```


## Referencias

- Sharp, R. S., Evangelou, S. y Limebeer, D. J. N. (2004). Advances in the modelling of motorcycle dynamics. *Multibody System Dynamics*, 12(3), 251–283.
 
- Pacejka, H. B. (2006). *Tyre and Vehicle Dynamics* (2.ª ed.). Butterworth-Heinemann.
- Cossalter, V. (2006). *Motorcycle Dynamics* (2.ª ed.). Lulu.

## Licencia

MIT, Consulta [LICENSE.md](LICENSE.md)