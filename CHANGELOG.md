# Registro de cambios (Changelog)

Todos los cambios notables de este paquete se documentan en este archivo.

El formato se basa en [Keep a Changelog](https://keepachangelog.com/es-ES/1.0.0/) y este proyecto sigue el [Versionado Semántico](https://semver.org/lang/es/).

## [Sin publicar]

## [0.8.1] - 2026-12-10

### Corregido
- La resistencia a la rodadura ya no se extrapola por encima de su rango de ajuste: `MotorcycleTireCoefficients.RollingResistanceMaxSpeedMps` (45,83 m/s = 165 km/h en los presets 120/70 y 180/55) mantiene f<sub>r</sub> constante por encima. La extrapolación del término V⁴ daba f<sub>r</sub> = 0,36 a 360 km/h y limitaba una MotoGP a ≈ 332 km/h.

### Añadido
- `MotorcycleTireAsset` avisa si la resistencia a la rodadura no tiene límite de velocidad.
- Test `RollingResistance_IsHeldConstantAboveFitRange`.

### Notas
- **Migración:** vuelve a cargar el preset de los `MotorcycleTireAsset` creados antes de esta versión; con el campo a 0 se mantiene el comportamiento anterior.

## [0.8.0] - 2026-12-10

### Añadido
- Deslizamiento combinado de Sharp, Evangelou y Limebeer (2004), §4.4: funciones de pérdida `MotorcycleTireModel.LongitudinalWeight` (G<sub>xα</sub>, ec. 23–24) y `LateralWeight` (G<sub>yκ</sub>, ec. 25–26), y `LongitudinalForceCombined` / `LateralForceCombined`.
- Momento autoalineante en deslizamiento combinado, `MotorcycleTireModel.AligningMomentCombined` (ec. 27–31), sin el término s·F<sub>x</sub>. `AligningMomentPureSlip` es el caso κ = 0.
- `MotorcycleTireModel.LongitudinalSlipStiffness` (K<sub>xκ</sub>, ec. 5) público.
- `MotorcycleTireCoefficients`: `RBx1`, `RBx2`, `CxAlpha`, `RBy1`, `RBy2`, `RBy3`, `CyKappa`, con los valores de Sharp et al. en los tres presets (§4.6).
- `MotorcycleTireAsset` avisa si faltan los coeficientes de deslizamiento combinado.
- Tests `MotorcycleCombinedSlipTests` (13), con datos de Pacejka (2006), Fig. 11.31, y de Sharp et al. (2004), Fig. 15.
- Documentación del deslizamiento combinado y su validación en `MotorcycleTireModel.md`, con la figura `validacion_combinado.png`.

### Cambiado
- `MotorcycleTireModel.EvaluateTire` usa el deslizamiento combinado y deja de recortar las fuerzas con la elipse de fricción. Con κ = 0 o α = 0 los resultados no cambian.
- `TireOutput.IsSaturated`, en el modelo de moto, indica que F<sub>x0</sub>(κ) o F<sub>y0</sub>(α, γ) han pasado su pico. `MagicFormula` mantiene la elipse.

### Notas
- **Migración:** los `MotorcycleTireAsset` creados antes de esta versión no tienen los coeficientes nuevos (las funciones de pérdida valen 1: sin pérdida ni elipse). Vuelve a cargar su preset desde el menú contextual del asset.
- Al frenar fuerte con deriva, M<sub>z</sub> no reproduce las medidas de Pacejka (Fig. 11.32), que necesitan el término s·F<sub>x</sub>; sus coeficientes no se conocen para neumáticos de moto.

## [0.7.0] - 2026-12-09

### Añadido
- Relajación lateral del neumático con el modelo de un punto de contacto de Pacejka (2006), §7.2.1–7.2.2: `TireRelaxationState` y `MotorcycleTireRelaxation`. La deflexión lateral de la carcasa se integra con la solución exacta de la ec. 7.7, estable con cualquier paso de tiempo.
- `MotorcycleTireModel.EvaluateTire(input, coeficientes, ref estado, Δt)`: F<sub>y</sub> y M<sub>z</sub> con el ángulo de deriva transitorio α′; el camber actúa sin retraso (Sharp et al., 2004, §4.8).
- Longitud de relajación dependiente de carga, camber y velocidad de Sharp et al. (2004), §4.8: `MotorcycleTireRelaxation.LateralRelaxationLength` y `LateralCarcassStiffness`.
- Baja velocidad sin velocidad mínima para α: limitador de la deflexión (Pacejka, ec. 7.25) y amortiguamiento de Besselink que se desvanece hasta 2,5 m/s (ec. 7.26 y 8.128). Con la moto parada el neumático es un muelle lateral de 116 kN/m delante y 103 kN/m detrás.
- `MotorcycleTireModel.CorneringStiffness` (K<sub>yα</sub>, ec. 10) público.
- `MotorcycleTireCoefficients`: `CarcassCompliance0/1/2` y `LowSpeedDampingNsPerM`, con valores en los presets 120/70 y 180/55.
- `MotorcycleTireAsset` avisa si faltan los datos de relajación.
- Tests `MotorcycleTireRelaxationTests` (19).
- Documentación de la relajación y su validación en `MotorcycleTireModel.md`, con la figura `validacion_relajacion.png`.

### Notas
- **Migración:** los `MotorcycleTireAsset` creados antes de esta versión tienen los coeficientes de relajación a 0 y usan la deriva estacionaria. Vuelve a cargar su preset desde el menú contextual del asset.
- La sobrecarga sin estado de `EvaluateTire` no cambia. `TireOutput.SlipAngleRad` devuelve α′ cuando se usa la relajación.
- El 160/70 (`Reference160_70`) no tiene datos de relajación.
- k<sub>V,low0</sub> no se ha medido para neumáticos de moto: conserva la constante de tiempo de la tabla 8.4 de Pacejka (2,57 ms).

## [0.6.0] - 2026-12-09

### Añadido
- Momento autoalineante M<sub>z</sub> en deslizamiento puro con camber (Sharp, Evangelou y Limebeer, 2004, ec. 14–22; Pacejka, 2006, 11.E33–11.E47): `MotorcycleTireModel.AligningMomentPureSlip`.
- Resistencia a la rodadura con la forma de Pacejka (2006, ec. 9.231): `MotorcycleTireModel.RollingResistanceCoefficient` y `RollingResistanceMoment`. Se anula de forma suave con la rueda parada (`RollingResistanceSmoothingSpeedMps` = 0,1 m/s).
- `TireOutput.AligningMomentNm` y `TireOutput.RollingResistanceMomentNm`, y un constructor con los momentos. El constructor anterior sigue existiendo y deja los momentos a 0.
- `MotorcycleTireCoefficients`: 21 coeficientes de M<sub>z</sub> (tabla III, con R<sub>0</sub> = radio de corona) y 4 de resistencia a la rodadura.
- Presets: M<sub>z</sub> de la tabla III para los tres neumáticos. Resistencia a la rodadura ajustada a la fórmula de Cooper (Cossalter, 2006, §2.3) con las presiones mínimas de Michelin en MotoGP (1,80 / 1,68 bar).
- `TireContactState.ToWorldAligningMoment`.
- `MotorcycleTireAsset` avisa si faltan los coeficientes de momento.
- Tests `MotorcycleTireMomentTests` (12), `AligningMomentValidationTests` (4) y 2 nuevos en `TireContactTests`.
- Documentación de los momentos y de su validación en `MotorcycleTireModel.md`, con las figuras `validacion_mz_fig11_32.png` y `validacion_mz_sharp_fig9_11.png`.

### Notas
- **Migración:** los `MotorcycleTireAsset` creados antes de esta versión tienen los coeficientes nuevos a 0. Vuelve a cargar su preset desde el menú contextual del asset.
- La tabla III de Sharp et al. (2004) parece tener una errata en q<sub>Ez1</sub>/q<sub>Ez2</sub> del 160/70: E<sub>t</sub> supera 1 por encima de ≈ 2,3 kN. El preset `Reference160_70` solo vale para M<sub>z</sub> hasta esa carga. Los presets 120/70 y 180/55 cumplen las restricciones en todo el rango.
- M<sub>z</sub> no incluye todavía el efecto del deslizamiento longitudinal (ec. 27–31): llega con el deslizamiento combinado en la v0.8.0.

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