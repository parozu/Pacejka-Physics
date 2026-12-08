# Pacejka Physics (`com.parozu.pacejkaphysics`)

Paquete de física de neumáticos basado en la **Fórmula Mágica de Pacejka** para Unity 6. El núcleo matemático es C# puro, sin `MonoBehaviour`, para que se pueda usar tanto en simulaciones deterministas como en entornos de entrenamiento con ML-Agents.

> Estado: **v0.5.1**. El objetivo del paquete es modelar neumáticos de moto (Pacejka, 2006, cap. 11).

## Instalación
 
En `Packages/manifest.json` de tu proyecto:
 
```json
"com.parozu.pacejkaphysics": "https://github.com/parozu/Pacejka-Physics.git#v0.5.1"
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
    TireOutput output = MotorcycleTireModel.EvaluateTire(input, rearTire);
    body.AddForceAtPosition(contact.ToWorldForce(output, fz), contact.ContactPoint);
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

## API pública (v0.5.1)

| Miembro | Para qué sirve |
|---|---|
| `MotorcycleTireModel.EvaluateTire` | Fuerzas de un neumático de moto (deslizamiento puro con camber grande) |
| `MotorcycleTireModel.LongitudinalForcePureSlip` / `LateralForcePureSlip` | Fx₀(κ) y Fy₀(α, γ), para dibujar curvas |
| `MotorcycleTireCoefficients` / `MotorcycleTirePresets` | Coeficientes y juegos publicados (120/70, 180/55, 160/70) |
| `MotorcycleTireGeometry` / `MotorcycleTireContact` | Geometría toroidal: carga normal, radio efectivo, altura y desplazamiento del contacto |
| `Unity.TireContact` / `Unity.TireContactState` | Contacto del neumático con el suelo en coordenadas de Unity |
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

Detalle completo y relación con los ejes de Unity en [`Documentation~/Conventions.md`](Documentation~/Conventions.md).

### Reglas de validación
- `NormalLoadN ≤ 0`: rueda en el aire. Fuerzas a 0; κ y α se calculan igualmente.
- `EffectiveRadiusM ≤ 0`: entrada inválida. Todo a 0.
- `SurfaceFriction < 0`: se trata como 0.
- Velocidad de avance cercana a 0: κ y α usan `DefaultMinSpeedMps` (2 m/s) como denominador, por estabilidad numérica.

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