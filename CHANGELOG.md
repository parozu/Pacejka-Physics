# Registro de cambios (Changelog)

Todos los cambios notables de este paquete se documentan en este archivo.

El formato se basa en [Keep a Changelog](https://keepachangelog.com/es-ES/1.0.0/) y este proyecto sigue el [Versionado Semántico](https://semver.org/lang/es/).

## [Sin publicar]

## [0.5.1] - 2026-12-08

### Corregido
- `MagicFormula.DefaultMinSpeedMps` pasa de 0,5 a 2 m/s. Con 0,5 m/s, una moto simulada a 500 Hz se volvía inestable cerca del reposo: las fuerzas longitudinales oscilaban de signo en cada paso. Criterio de estabilidad documentado en la constante. Afecta a `MagicFormula` y `MotorcycleTireModel`; por encima de 2 m/s los resultados no cambian.

## [0.5.0] - 2026-12-08

### Añadido
- `MotorcycleTireGeometry`: radio libre, radio de corona, rigidez y amortiguamiento radiales, y gradiente η del radio efectivo.
- `MotorcycleTireContact` (núcleo): carga normal, radio efectivo de rodadura con camber y deflexión, altura del centro de la rueda y desplazamiento lateral del contacto.
- `MotorcycleTirePresets.Front120_70Geometry` y `Rear180_55Geometry` (Sharp et al., 2004, §4.3 y tabla A.V; R0 por designación del neumático).
- `TireContact.Solve` y `TireContactState` (ensamblado Unity): punto de contacto, centro de corona, ejes del neumático, camber y deflexión de un neumático toroidal sobre el suelo (Sharp et al., 2004, §3). Incluye `ToTireInput` y `ToWorldForce`.
- `MotorcycleTireAsset` guarda también la geometría, y los presets la cargan.
- `Documentation~/ContactGeometry.md`.
- Tests `MotorcycleTireContactTests` (8) y `TireContactTests` (7).

### Notas
- Con el modelo toroidal, el momento de vuelco aparece solo al aplicar las fuerzas en el punto de contacto real; no hay que añadir M<sub>x</sub>.
- Se renumera la hoja de ruta para que las versiones sigan el orden de publicación: el deslizamiento combinado pasa a ser la v0.8.0 (la nota de la 0.4.0 que dice "v0.6.0" se refiere a esa versión).

## [0.4.0] - 2026-12-08

### Añadido
- `MotorcycleTireModel`: Fórmula Mágica de moto en deslizamiento puro con camber grande (Sharp, Evangelou y Limebeer, 2004, ec. 1–13; Pacejka, 2006, 11.E9–11.E32).
  - `EvaluateTire(in TireInput, in MotorcycleTireCoefficients)`.
  - `LongitudinalForcePureSlip` y `LateralForcePureSlip`, públicas para dibujar curvas.
- `MotorcycleTireCoefficients` y `MotorcycleTirePresets` con tres juegos publicados: `Front120_70`, `Rear180_55` y `Reference160_70` (Sharp et al., 2004, tablas I y II y §4.5).
- `MotorcycleTireAsset` (ensamblado Unity): `ScriptableObject` con menú contextual para cargar los presets.
- `Documentation~/MotorcycleTireModel.md` con ecuaciones, fuentes y resultados de validación, y la figura `validacion_fig11_31.png`.
- Tests: `MotorcycleTireModelTests` (signos, validación de entradas, restricciones de los coeficientes, rangos de Cossalter) y `Figure11_31ValidationTests` (13 curvas extraídas de Pacejka, 2006, Fig. 11.31).

### Cambiado
- La documentación de `TireInput.SurfaceFriction` aclara su significado en cada modelo: μ absoluto en `MagicFormula` y λμ relativo en `MotorcycleTireModel`.

### Notas
- El deslizamiento combinado usa provisionalmente la elipse de fricción. Se sustituirá por las funciones de pérdida de Sharp et al. (2004, §4.4) en la v0.6.0.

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