# Pacejka Physics (`com.parozu.pacejkaphysics`)

Paquete de física de neumáticos basado en la **Fórmula Mágica de Pacejka** para Unity 6. El núcleo matemático es C# puro, sin `MonoBehaviour`, para que se pueda usar tanto en simulaciones deterministas como en entornos de entrenamiento con ML-Agents.

> Estado: **v0.1.0**, versión inicial. El objetivo del paquete es modelar neumáticos de moto (Pacejka, 2006, cap. 11).

## Instalación
 
En `Packages/manifest.json` de tu proyecto:
 
```json
"com.parozu.pacejkaphysics": "https://github.com/parozu/Pacejka-Physics.git#v0.1.0"
```


## Contenido (v0.1.0)
 
- `MagicFormula.Evaluate`: evaluación de la fórmula mágica (B, C, D, E, Sh, Sv).
- Deslizamiento longitudinal κ y ángulo de deriva α, protegidos frente a velocidades cercanas a cero.
- Sensibilidad a la carga normal Fz y multiplicador de adherencia μ.
- Influencia del camber γ (desplazamiento horizontal y empuje lateral).
- Combinación de Fx y Fy en una elipse de fricción.
- Tests EditMode con NUnit.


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