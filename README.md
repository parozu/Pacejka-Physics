# Pacejka Physics (`com.parozu.pacejkaphysics`)

Paquete de física de neumáticos basado en la **Fórmula Mágica de Pacejka** para Unity 6. El núcleo matemático es C# puro, sin `MonoBehaviour`, para que se pueda usar tanto en simulaciones deterministas como en entornos de entrenamiento con ML-Agents.

> Estado: **v0.2.0**. El objetivo del paquete es modelar neumáticos de moto (Pacejka, 2006, cap. 11).

## Instalación
 
En `Packages/manifest.json` de tu proyecto:
 
```json
"com.parozu.pacejkaphysics": "https://github.com/parozu/Pacejka-Physics.git#v0.2.0"
```


## Uso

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

## API pública (v0.2.0)

| Miembro | Para qué sirve |
|---|---|
| `MagicFormula.EvaluateTire` | Calcula Fx y Fy de un neumático a partir de `TireInput` y `TireParameters` |
| `MagicFormula.Evaluate` | Evalúa una curva de la Fórmula Mágica (útil para dibujar curvas) |
| `MagicFormula.ComputeLongitudinalSlip` | Deslizamiento longitudinal κ |
| `MagicFormula.ComputeSlipAngleRad` | Ángulo de deriva α |
| `MagicFormula.DefaultMinSpeedMps` | Velocidad mínima usada en κ y α cerca del reposo |
| `TireInput` / `TireOutput` / `TireParameters` | Entrada, salida y parámetros de un neumático |
| `PacejkaCurveParams`, `CamberInfluenceParams`, `LoadSensitivityParams` | Bloques de parámetros |

### Reglas de validación
- `NormalLoadN ≤ 0`: rueda en el aire. Fuerzas a 0; κ y α se calculan igualmente.
- `EffectiveRadiusM ≤ 0`: entrada inválida. Todo a 0.
- `SurfaceFriction < 0`: se trata como 0.
- Velocidad de avance cercana a 0: κ y α usan `DefaultMinSpeedMps` como denominador.

## Estructura
 
```text
Pacejka-Physics/
├── package.json
├── README.md
├── CHANGELOG.md
├── LICENSE.md
├── Runtime/        Parozu.PacejkaPhysics (núcleo)
├── Editor/         Parozu.PacejkaPhysics.Editor (herramientas de editor)
└── Tests/
    └── EditMode/   Parozu.PacejkaPhysics.Tests.EditMode
```


## Referencias
 
- Pacejka, H. B. (2006). *Tyre and Vehicle Dynamics* (2.ª ed.). Butterworth-Heinemann.
- Cossalter, V. (2006). *Motorcycle Dynamics* (2.ª ed.). Lulu.

## Licencia

MIT, Consulta [LICENSE.md](LICENSE.md)