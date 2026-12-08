# Registro de cambios (Changelog)

Todos los cambios notables de este paquete se documentan en este archivo.

El formato se basa en [Keep a Changelog](https://keepachangelog.com/es-ES/1.0.0/) y este proyecto sigue el [Versionado Semántico](https://semver.org/lang/es/).

## [Sin publicar]

## [0.3.0] - 2026-12-08

### Añadido
- Convención de ejes y signos "SAE adaptada" de Pacejka (2006), Apéndice 1, documentada en `Documentation~/Conventions.md` y en la documentación XML de `TireInput`, `TireOutput` y `MagicFormula`.
- `TireVector`: vector en ejes del neumático (x delante, y derecha, z abajo).
- Ensamblado `Parozu.PacejkaPhysics.Unity` (depende de `UnityEngine`):
  - `TireAxes`: conversión de vectores normales y angulares entre ejes Unity y ejes del neumático.
  - `TireParametersAsset`: `ScriptableObject` para guardar juegos de parámetros con su fuente (menú *Create → Pacejka Physics → Tire Parameters*).
- Tests de convención de signos (`SignConventionTests`) y de conversión de ejes (`TireAxesTests`).

### Cambiado
- La convención de signos deja de ser provisional. El comportamiento numérico no cambia: el código de la v0.2.0 ya cumplía la convención del libro.

## [0.2.0] - 2026-12-08

### Añadido
- `MagicFormula.EvaluateTire(in TireInput, in TireParameters)`: punto de entrada único para evaluar un neumático.
- `TireInput`, `TireOutput` (inmutable) y `TireParameters` para agrupar entradas, salidas y parámetros.
- `TireOutput` devuelve κ, α e `IsSaturated` (neumático en el límite de adherencia).
- Constante `MagicFormula.DefaultMinSpeedMps` y sobrecargas de `ComputeLongitudinalSlip` y `ComputeSlipAngleRad` con `minSpeedMps` explícito.
- Documentación XML en toda la API pública.
- `AssemblyInfo.cs` con `InternalsVisibleTo` para el ensamblado de tests.

### Cambiado
- La elipse de fricción usa límites separados por eje: Fx,max = pico·Longitudinal.D y Fy,max = pico·Lateral.D.
- Reglas de validación documentadas: carga ≤ 0 → fuerzas a 0 (se mantienen κ y α); radio ≤ 0 → todo a 0; μ < 0 → se trata como 0.
- `LoadSensitivityParams`: `NominalLoadFz` → `NominalLoadN` y `LoadFactorSlope` → `PeakLoadSlope`.
- Cada tipo público está en su propio archivo.
- El núcleo no depende de `UnityEngine` (`noEngineReferences: true`).

### Eliminado
- Rutinas de 1, 3 y 4+ ruedas: `ComputeOneWheelNormalLoad`, `EvaluateOneWheelTire`, `EvaluateTwoWheelTire`, `EvaluateThreeWheelTire`, `EvaluateMultiWheelTire`, `ComputeThreeWheelNormalLoads`, `ComputeFourWheelAxleLoads` y `TrikeWheelLayout`.
- `ComputeTwoWheelLoadTransfer`: la transferencia de carga es física del vehículo y pasa al proyecto que use el paquete.
- `WheelSample2D` (sustituido por `TireInput`) y `TireForceResult` (sustituido por `TireOutput`).
- Parámetro por defecto `minSpeed` (sustituido por sobrecargas) y parámetro `lateralScale` de la elipse.
- Pasan a `internal`: `ComputeLoadScaledPeak` (ahora `ComputePeakForce`), `EvaluateLateralWithCamber` y `CombineForcesEllipse` (ahora `ClampToFrictionEllipse`).

## [0.1.0] - 2026-12-07

### Añadido
- Núcleo `MagicFormula` con evaluación de la fórmula mágica, deslizamiento longitudinal (κ), ángulo de deriva (α), escalado por sensibilidad a la carga, efecto del camber (`EvaluateLateralWithCamber`) y limitación por elipse de fricción (`CombineForcesEllipse`).
- Rutinas de reparto de carga y evaluación para vehículos de 1, 2, 3 y 4 o más ruedas.
- Tests EditMode (`MagicFormulaTests`): punto sin deslizamiento, crecimiento con deslizamiento positivo, estabilidad cerca de velocidad cero, signo del ángulo de deriva, empuje por camber y límite de la elipse de fricción.

### Corregido
- Protegidos los denominadores de κ y α frente a velocidades de avance cercanas a cero (`minSpeed`) para evitar `NaN` o `Infinity`.