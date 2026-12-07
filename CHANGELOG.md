# Registro de cambios (Changelog)

Todos los cambios notables de este paquete se documentan en este archivo.

El formato se basa en [Keep a Changelog](https://keepachangelog.com/es-ES/1.0.0/) y este proyecto sigue el [Versionado Semántico](https://semver.org/lang/es/).

## [Sin publicar]

## [0.1.0] - 2026-12-07

### Añadido
- Núcleo `MagicFormula` con evaluación de la fórmula mágica, deslizamiento longitudinal (κ), ángulo de deriva (α), escalado por sensibilidad a la carga, efecto del camber (`EvaluateLateralWithCamber`) y limitación por elipse de fricción (`CombineForcesEllipse`).
- Rutinas de reparto de carga y evaluación para vehículos de 1, 2, 3 y 4 o más ruedas.
- Tests EditMode (`MagicFormulaTests`): punto sin deslizamiento, crecimiento con deslizamiento positivo, estabilidad cerca de velocidad cero, signo del ángulo de deriva, empuje por camber y límite de la elipse de fricción.

### Corregido
- Protegidos los denominadores de κ y α frente a velocidades de avance cercanas a cero (`minSpeed`) para evitar `NaN` o `Infinity`.