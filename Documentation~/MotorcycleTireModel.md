# Modelo de neumático de moto (`MotorcycleTireModel`)

## Fuentes

- **Ecuaciones y coeficientes:** Sharp, R. S., Evangelou, S. y Limebeer, D. J. N. (2004). *Advances in the modelling of motorcycle dynamics*. Multibody System Dynamics, 12(3), 251–283. §4.1, §4.2 y §4.5; tablas I y II.
- **Formulación de referencia:** Pacejka, H. B. (2006). *Tyre and Vehicle Dynamics* (2.ª ed.). §11.6.1, ec. 11.E9–11.E32.
- **Datos de validación:** Pacejka (2006), Fig. 11.31 y 11.32 (págs. 584–585): neumático 160/70 ZR17 medido en el Delft Tyre Test Trailer. Sharp et al. (2004), Figs. 9–11.
- **Resistencia a la rodadura:** forma de Pacejka (2006), ec. 9.231, ajustada a la fórmula de Cooper que recoge Cossalter, V. (2006). *Motorcycle Dynamics* (2.ª ed.), §2.3.
- **Deslizamiento combinado:** Sharp et al. (2004), §4.4 y §4.6, ec. (23)–(31); Pacejka (2006), 11.E50–11.E77. Datos de validación: Pacejka (2006), Fig. 11.31–11.32, y Sharp et al. (2004), Fig. 15.
- **Relajación lateral:** longitudes de Sharp et al. (2004), §4.8, con el modelo de un punto de contacto de Pacejka (2006), §7.2.1–7.2.2, y su tratamiento de baja velocidad (ec. 7.25, 7.26, §8.6 y tabla 8.4). Rangos de comprobación: Cossalter (2006), §2.5.7 y §2.8.

El artículo usa la formulación de Pacejka §11.6.1 **sin desplazamientos** (S<sub>Hx</sub>, S<sub>Vx</sub>, S<sub>Hy</sub> = 0) para representar un neumático simétrico izquierda/derecha.

## Ecuaciones implementadas (deslizamiento puro)

df<sub>z</sub> = (F<sub>z</sub> − F<sub>z0</sub>) / F<sub>z0</sub>

**Longitudinal** (artículo ec. 1–6; Pacejka 11.E9–11.E16):

- F<sub>x0</sub> = D<sub>x</sub> sin[C<sub>x</sub> arctan{B<sub>x</sub>κ − E<sub>x</sub>(B<sub>x</sub>κ − arctan(B<sub>x</sub>κ))}]
- D<sub>x</sub> = λ<sub>μ</sub>(p<sub>Dx1</sub> + p<sub>Dx2</sub> df<sub>z</sub>) F<sub>z</sub>
- E<sub>x</sub> = (p<sub>Ex1</sub> + p<sub>Ex2</sub> df<sub>z</sub> + p<sub>Ex3</sub> df<sub>z</sub>²)(1 − p<sub>Ex4</sub> sgn κ), limitado a ≤ 1
- K<sub>xκ</sub> = F<sub>z</sub>(p<sub>Kx1</sub> + p<sub>Kx2</sub> df<sub>z</sub>) exp(p<sub>Kx3</sub> df<sub>z</sub>)
- B<sub>x</sub> = K<sub>xκ</sub> / (C<sub>x</sub> D<sub>x</sub>)

**Lateral con camber** (artículo ec. 7–13; Pacejka 11.E19–11.E32):

- F<sub>y0</sub> = D<sub>y</sub> sin[C<sub>y</sub> arctan{B<sub>y</sub>α − E<sub>y</sub>(B<sub>y</sub>α − arctan(B<sub>y</sub>α))} + C<sub>γ</sub> arctan{B<sub>γ</sub>γ − E<sub>γ</sub>(B<sub>γ</sub>γ − arctan(B<sub>γ</sub>γ))}]
- D<sub>y</sub> = λ<sub>μ</sub> F<sub>z</sub> p<sub>Dy1</sub> exp(p<sub>Dy2</sub> df<sub>z</sub>) / (1 + p<sub>Dy3</sub> γ²)
- E<sub>y</sub> = p<sub>Ey1</sub> + p<sub>Ey2</sub> γ² + p<sub>Ey4</sub> γ sgn α, limitado a ≤ 1
- K<sub>yα</sub> = p<sub>Ky1</sub> F<sub>z0</sub> sin[p<sub>Ky2</sub> arctan{F<sub>z</sub> / ((p<sub>Ky3</sub> + p<sub>Ky4</sub> γ²) F<sub>z0</sub>)}] / (1 + p<sub>Ky5</sub> γ²)
- B<sub>y</sub> = K<sub>yα</sub> / (C<sub>y</sub> D<sub>y</sub>)
- K<sub>yγ</sub> = (p<sub>Ky6</sub> + p<sub>Ky7</sub> df<sub>z</sub>) F<sub>z</sub>
- B<sub>γ</sub> = K<sub>yγ</sub> / (C<sub>γ</sub> D<sub>y</sub>)

Ángulos en radianes. Convención "SAE adaptada" (ver `Conventions.md`): α y γ positivos generan F<sub>y</sub> positiva (hacia la derecha).

**λ<sub>μ</sub>** (`TireInput.SurfaceFriction`) escala los picos respecto a la superficie de ensayo (1 = referencia). Las rigideces K no cambian, así que B se ajusta para conservarlas.

**Deslizamiento combinado:** desde la v0.8.0, con las funciones de pérdida de Sharp et al. (2004); ver la sección propia más abajo. Hasta entonces se usaba una elipse de fricción provisional.

## Juegos de coeficientes (`MotorcycleTirePresets`)

| Preset | Neumático | F<sub>z0</sub> | Lateral | Longitudinal |
|---|---|---|---|---|
| `Front120_70` | 120/70 ZR17 delantero | 1100 N | Tabla II (fila central) | Tabla I con p<sub>Dx1</sub> = 1,381 y p<sub>Dx2</sub> = −0,04143 (§4.5) |
| `Rear180_55` | 180/55 ZR17 trasero | 1600 N | Tabla II (fila inferior) | Tabla I con p<sub>Dx1</sub> = 1,355 y p<sub>Dx2</sub> = −0,0603 (§4.5) |
| `Reference160_70` | 160/70 ZR17 | 1600 N | Tabla II (fila superior) | Tabla I |

Según el artículo, los coeficientes cumplen sus restricciones (D > 0, E < 1, C<sub>y</sub> + C<sub>γ</sub> < 2) para cargas de hasta unos 20 kN y camber de hasta 70°. El test `Presets_SatisfyPublishedConstraints_InOperatingRange` lo comprueba para F<sub>z</sub> = 200–4000 N y γ = ±60°.

## Validación frente a Pacejka (2006), Fig. 11.31

**Método:** la figura del PDF del libro es vectorial. Se han extraído los trazados de las curvas *MF-fit* y de las medidas, calibrando los ejes con las marcas de graduación. Las curvas del libro se comparan con `MotorcycleTireModel` usando `Reference160_70`.

![Validación](validacion_fig11_31.png)

Error frente a las curvas *MF-fit* del libro en los puntos de los tests (α = −8…8°, κ = −1…−0,02):

| Curva | RMS [kN] | Máximo [kN] |
|---|---|---|
| Fy(α), γ = 0°, Fz = 1000 N | 0,046 | 0,077 |
| Fy(α), γ = 0°, Fz = 2000 N | 0,055 | 0,101 |
| Fy(α), γ = 0°, Fz = 3000 N | 0,059 | 0,074 |
| Fy(α), γ = −30°, Fz = 3000 N | 0,095 | 0,180 |
| Fy(α), γ = −20°, Fz = 3000 N | 0,055 | 0,086 |
| Fy(α), γ = −15°, Fz = 3000 N | 0,033 | 0,052 |
| Fy(α), γ = −10°, Fz = 3000 N | 0,014 | 0,020 |
| Fy(α), γ = −5°, Fz = 3000 N | 0,037 | 0,055 |
| Fy(α), γ = 0°, Fz = 3000 N | 0,067 | 0,088 |
| Fy(α), γ = 5°, Fz = 3000 N | 0,101 | 0,126 |
| Fx(κ), Fz = 1000 N | 0,040 | 0,073 |
| Fx(κ), Fz = 2000 N | 0,059 | 0,108 |
| Fx(κ), Fz = 3000 N | 0,060 | 0,099 |

Todos los errores máximos están por debajo de 0,2 kN (≈ 6 % del pico a 3 kN). Las diferencias tienen dos causas:

1. El artículo elimina los desplazamientos para obtener un neumático simétrico, mientras que el ajuste del libro conserva el pequeño desplazamiento de las medidas (≈ −0,05 kN a α = 0).
2. Los dos ajustes son independientes: el del libro y el del artículo se hicieron sobre los mismos datos con métodos distintos.

Los tests `Figure11_31ValidationTests` comprueban estas cotas automáticamente (0,20 kN por punto y 0,11 kN RMS por curva).

## Momento autoalineante (v0.6.0)

Artículo ec. 14–22; Pacejka 11.E33–11.E47 sin desplazamientos:

- M<sub>z0</sub> = −t·F<sub>y0,γ=0</sub> + M<sub>zr0</sub>
- t = D<sub>t</sub> cos[C<sub>t</sub> arctan{B<sub>t</sub>α − E<sub>t</sub>(B<sub>t</sub>α − arctan(B<sub>t</sub>α))}] / √(1 + α²)
- B<sub>t</sub> = (q<sub>Bz1</sub> + q<sub>Bz2</sub> df<sub>z</sub>)(1 + q<sub>Bz5</sub>|γ| + q<sub>Bz6</sub>γ²) / λ<sub>μ</sub>
- C<sub>t</sub> = q<sub>Cz1</sub>
- D<sub>t</sub> = F<sub>z</sub>(R<sub>0</sub>/F<sub>z0</sub>)(q<sub>Dz1</sub> + q<sub>Dz2</sub> df<sub>z</sub>)(1 + q<sub>Dz3</sub>|γ| + q<sub>Dz4</sub>γ²)
- E<sub>t</sub> = (q<sub>Ez1</sub> + q<sub>Ez2</sub> df<sub>z</sub>){1 + q<sub>Ez5</sub>γ(2/π) arctan(B<sub>t</sub>C<sub>t</sub>α)}, limitado a ≤ 1
- M<sub>zr0</sub> = D<sub>r</sub> cos[arctan(B<sub>r</sub>(α + S<sub>Hr</sub>))]
- S<sub>Hr</sub> = (q<sub>Hz3</sub> + q<sub>Hz4</sub> df<sub>z</sub>)γ
- B<sub>r</sub> = q<sub>Bz9</sub>/λ<sub>μ</sub> + q<sub>Bz10</sub> B<sub>y</sub>C<sub>y</sub>
- D<sub>r</sub> = λ<sub>μ</sub> F<sub>z</sub>R<sub>0</sub>{(q<sub>Dz8</sub> + q<sub>Dz9</sub> df<sub>z</sub>)γ + (q<sub>Dz10</sub> + q<sub>Dz11</sub> df<sub>z</sub>)γ|γ|} / √(1 + α²)

**R<sub>0</sub> es el radio de corona** (0,06 m en el 120/70, 0,09 m en el 180/55, 0,08 m en el 160/70), no el radio de la rueda como en Pacejka: así lo define el artículo (§4.3) y con él se ajustaron los coeficientes. Se guarda en `AligningMomentReferenceRadiusM`.

λ<sub>μ</sub> actúa como en Pacejka (11.E41, 11.E46 y 11.E47). Los momentos se refieren al punto de contacto real del neumático toroidal, así que no hay término s·F<sub>x</sub> (artículo §4.4.3) ni M<sub>x</sub> (§3). El efecto del deslizamiento longitudinal sobre M<sub>z</sub> (ec. 27–31) llega en la v0.8.0.

### Validación del momento autoalineante

**Neumáticos de la moto (120/70 y 180/55) frente a Sharp et al. (2004), Figs. 10 y 11.** Las figuras están rasterizadas. En rojo, la implementación con los coeficientes publicados sobre el ajuste del artículo (líneas finas) y las medidas (líneas gruesas):

![Validación frente a Sharp et al. (2004)](validacion_mz_sharp_fig9_11.png)

Las curvas rojas coinciden con las finas en las 24 combinaciones de carga y camber. La comparación numérica se hizo así:

- Se buscó la línea fina más cercana a cada curva del modelo en ±5 píxeles (±3,6 N·m), en los tramos sin medidas encima (|β| = 0,125–0,195).
- Error RMS de 0,2 a 2,3 N·m según la curva.
- Al escalar el modelo un 5 %, el error RMS global pasa de 1,2 a 2,2 N·m, así que la comparación distingue diferencias de ese orden.

Los tests usan 24 puntos digitalizados (β = −0,18 y −0,15; γ = 0, 10 y 20°; 2400 y 3200 N) con 2,5 N·m de tolerancia. Se eligieron esos puntos porque ahí las curvas están separadas entre sí, no por su error.

**160/70 frente a Pacejka (2006), Fig. 11.32** (vectorial):

![Validación frente a Pacejka Fig. 11.32](validacion_mz_fig11_32.png)

| Curva | RMS [N·m] | Máximo [N·m] |
|---|---|---|
| Mz(α), γ = 0, Fz = 1000 N | 0,88 | 1,45 |
| Mz(α), γ = 0, Fz = 2000 N | 2,57 | 3,59 |
| Mz(α), γ = 0, Fz = 3000 N | no se cumple | — |

A 3000 N la curva no se parece a la del libro ni a la de la Fig. 9 del propio artículo. Con los q<sub>Ez</sub> publicados, E<sub>t</sub> = −3,92 + 10,81·df<sub>z</sub> vale 5,5 a 3 kN, aunque el artículo exige E<sub>t</sub> < 1. El E<sub>t</sub> que mejor reproduce cada curva del libro vale −5,6, −1,9 y −0,5 a 1, 2 y 3 kN. Esos valores ni siquiera siguen una recta en df<sub>z</sub>, así que no se puede deducir qué coeficiente está mal. Lo más probable es una errata en q<sub>Ez1</sub>/q<sub>Ez2</sub> de la fila del 160/70.

Para comprobar los términos de camber se fijó E<sub>t</sub> = −0,46 a 3 kN (figura derecha). Las siete curvas de camber del libro se reproducen con un error RMS de 1,9 a 5,5 N·m. La mayor parte viene del desplazamiento de las medidas que el ajuste simétrico no tiene (+4 N·m a α = 0 con γ = 0).

El 120/70 y el 180/55 cumplen B<sub>t</sub> > 0 y E<sub>t</sub> < 1 para F<sub>z</sub> = 200–4000 N, γ = ±60° y α = ±45° (test `AligningMomentConstraints_HoldInOperatingRange`).

## Resistencia a la rodadura (v0.6.0)

- f<sub>r</sub> = q<sub>sy1</sub> + q<sub>sy3</sub>|V<sub>x</sub>/V<sub>0</sub>| + q<sub>sy4</sub>(V<sub>x</sub>/V<sub>0</sub>)⁴ (Pacejka, 2006, ec. 9.231)
- M<sub>y</sub> = −f<sub>r</sub>·F<sub>z</sub>·R<sub>e</sub>·(2/π)·atan(V<sub>r</sub>/V<sub>s</sub>), con V<sub>r</sub> = Ω·R<sub>e</sub> y V<sub>s</sub> = 0,1 m/s

La fuerza de resistencia equivalente en el contacto es f<sub>r</sub>·F<sub>z</sub>, como la define Cossalter (2006, §2.3). El arctan, como el de Pacejka 4.E70, anula el momento de forma suave cuando la rueda se para, para que no cambie de signo de golpe.

Los coeficientes de los presets se ajustaron por mínimos cuadrados a la fórmula de Cooper (Cossalter, 2006, §2.3) entre 0 y 165 km/h. Se usaron V<sub>0</sub> = 16,7 m/s y las presiones mínimas de Michelin en MotoGP para 2026: 1,80 bar delante y 1,68 bar detrás.

| | q<sub>sy1</sub> | q<sub>sy3</sub> | q<sub>sy4</sub> | Error máximo 0–165 km/h |
|---|---|---|---|---|
| 120/70 (1,80 bar) | 0,01708 | 0,00500 | 2,268·10⁻⁴ | 7,7 % (a 0 km/h) |
| 180/55 (1,68 bar) | 0,01769 | 0,00536 | 2,430·10⁻⁴ | 7,9 % (a 0 km/h) |

| Velocidad | f<sub>r</sub> trasero (modelo) | Cooper |
|---|---|---|
| 0 km/h | 0,0177 | 0,0192 |
| 100 km/h | 0,0285 | 0,0287 |
| 165 km/h | 0,0462 | 0,0434 (rama baja) / 0,0579 (rama alta) |
| 300 km/h | 0,0462 (constante desde v0.8.1; antes 0,195) | 0,167 (rama alta) |
| 360 km/h | 0,0462 (constante desde v0.8.1; antes 0,362) | 0,235 (rama alta) |

Por encima de 165 km/h el modelo extrapola. La fórmula de Cooper tiene otra rama para alta velocidad, pero es discontinua en 165 km/h y la forma de Pacejka no puede seguir las dos a la vez: un ajuste a todo el rango 0–360 km/h deja errores del 21 % en ambos tramos. Las dos fórmulas son de neumáticos de calle de los años 90 y dan valores muy altos a velocidades de MotoGP. Conviene revisarlas si aparecen datos de neumáticos de competición.

**Desde la v0.8.1** f<sub>r</sub> se mantiene constante por encima de 165 km/h (`RollingResistanceMaxSpeedMps` = 45,83 m/s, el final del ajuste) en lugar de extrapolar el término V⁴. Con la extrapolación, la MotoGP del TFG (240 kg, 280 CV, C<sub>D</sub>A = 0,312 m²) no pasaba de ≈ 332 km/h en el equilibrio de fuerzas; con f<sub>r</sub> constante llega a ≈ 364 km/h (356 km/h en la simulación completa, con el deslizamiento del neumático), cerca del récord de 368,6 km/h (Mugello, 2026). No hay datos de neumáticos de competición a esas velocidades: es la opción que no inventa comportamiento fuera del rango medido.

El 160/70 no tiene datos de resistencia a la rodadura (q<sub>sy</sub> = 0).

## Relajación lateral (v0.7.0)

La fuerza lateral y el momento por deriva no aparecen al instante: la carcasa tiene que deformarse, y eso pide rodar una distancia del orden de la longitud de relajación σ. Sharp et al. (2004, §4.8) consideran imprescindible incluirla para reproducir los modos de alta frecuencia (wobble). Se activa con la sobrecarga `EvaluateTire(input, coeficientes, ref estado, Δt)`; la sobrecarga sin estado sigue siendo el modelo estacionario.

### Modelo

Modelo de un punto de contacto de Pacejka (2006), §7.2.1–7.2.2 (Fig. 7.1). El punto de contacto está unido a la llanta por un muelle lateral C<sub>Fy</sub>. Su deflexión v<sub>α</sub> (`TireRelaxationState.LateralDeflectionM`) cumple

- dv<sub>α</sub>/dt + |V<sub>x</sub>|·v<sub>α</sub>/σ<sub>α</sub> = −V<sub>sy</sub> (ec. 7.7)
- tan α′ = v<sub>α</sub>/σ<sub>α</sub> (ec. 7.14), y F<sub>y</sub> = F<sub>y</sub>(α′, γ, F<sub>z</sub>), M<sub>z</sub> = M<sub>z</sub>(α′, γ, F<sub>z</sub>) con la Fórmula Mágica (ec. 7.21–7.24, modelo semi-no lineal)

Longitud de relajación de Sharp et al. (2004), §4.8, ajustada a medidas del 120/70 y el 180/55:

- σ<sub>f</sub> = K<sub>yα</sub>·(8,633·10⁻⁶ + 3,725·10⁻⁸·V + 8,389·10⁻¹⁰·V²)
- σ<sub>r</sub> = K<sub>yα</sub>·(9,694·10⁻⁶ − 1,333·10⁻⁸·V + 1,898·10⁻⁹·V²)

con K<sub>yα</sub>(F<sub>z</sub>, γ) de la ec. (10) del artículo (`MotorcycleTireModel.CorneringStiffness`). Como σ<sub>α</sub> = C<sub>Fα</sub>/C<sub>Fy</sub> (Pacejka, ec. 7.6), el paréntesis es la flexibilidad lateral 1/C<sub>Fy</sub>; en el código son `CarcassCompliance0/1/2`.

Decisiones:

- **Solo se retrasa la deriva.** El camber actúa sin retraso, como en Sharp et al. (§4.8: el camber genera fuerza geométricamente; la deriva, deformando la carcasa). Cossalter (§2.5.7) cita ensayos con relajación de camber casi nula. Pacejka (ec. 7.11) la retrasa con la misma σ; no se ha seguido.
- **El estado es la deflexión, no α′.** Pacejka (§7.2.2) lo recomienda: con F<sub>z</sub> variable, la fuerza sale de la deformación real. Con σ constante es idéntico a la forma σ·β̇₁/V + β₁ = β de Sharp.
- **Solo relajación lateral.** El deslizamiento longitudinal sigue sin retraso: no hay datos de C<sub>Fx</sub> para neumáticos de moto.

### Integración

Con V<sub>x</sub>, V<sub>sy</sub> y σ constantes durante el paso, la ec. 7.7 tiene solución exacta:

v<sub>α</sub>(t+Δt) = v<sub>α</sub>·e<sup>−kΔt</sup> − V<sub>sy</sub>·(1 − e<sup>−kΔt</sup>)/k,  k = |V<sub>x</sub>|/σ<sub>α</sub>

Es estable con cualquier Δt y con V<sub>x</sub> = 0 se reduce a v<sub>α</sub> − V<sub>sy</sub>·Δt. El estado se avanza antes de evaluar las fuerzas, así que con la moto parada el muelle de la carcasa y la masa forman un integrador simpléctico (no gana ni pierde energía).

### Baja velocidad

Con la moto parada la ec. 7.7 integra V<sub>sy</sub> y el neumático es un muelle lateral de rigidez C<sub>Fy0</sub> = 1/a<sub>0</sub>: 116 kN/m delante y 103 kN/m detrás, dentro de los 100–250 kN/m de Cossalter (§2.8). Ya no hace falta la velocidad mínima de 2 m/s para α (κ la sigue usando). Por debajo de V<sub>low</sub> = 2,5 m/s (Pacejka, §8.6) se añaden:

- **Limitador** (ec. 7.25): si |tan α′| > A·α<sub>sl</sub>, con α<sub>sl</sub> = 3D<sub>y</sub>/K<sub>yα</sub> y A = 1, y la deflexión sigue creciendo, se congela.
- **Amortiguamiento** de Besselink (ec. 7.26 aplicada a la deriva): tan α′ = v<sub>α</sub>/σ<sub>α</sub> − (k<sub>V,low</sub>/K<sub>yα</sub>)·V<sub>sy</sub>, con k<sub>V,low</sub> = ½·k<sub>V,low0</sub>·(1 + cos(π|V<sub>x</sub>|/V<sub>low</sub>)) (ec. 8.128). Sin él, la oscilación con la moto parada no se amortigua, como observa Pacejka (§7.2.2). No hay medidas para neumáticos de moto; k<sub>V,low0</sub> mantiene la constante de tiempo de la tabla 8.4, k<sub>V,low0</sub>/C<sub>F</sub> = 770/300 000 = 2,57 ms: 297 N·s/m delante y 265 N·s/m detrás.

σ se limita inferiormente a σ<sub>min</sub> = 0,02 m (tabla 8.4) para cargas muy bajas. Sin carga, la deflexión vuelve a 0.

### Validación

![Validación de la relajación](validacion_relajacion.png)

Datos generados con el C# del paquete:

| Comprobación | Referencia | Resultado |
|---|---|---|
| Escalón de deriva, Δt = 1, 5 y 20 ms | Solución exacta de la ec. 7.7 | Error < 10⁻³ en α′/α con los tres pasos |
| Fuerza tras rodar σ | 63 % del valor estacionario (Cossalter §2.5.7) | 63,2 % |
| Deriva sinusoidal 3 y 10 Hz a 30 m/s | Retraso de primer orden: \|H\| = 1/√(1+(ωσ/V)²), fase −atan(ωσ/V) | \|H\| ±0,5 %, fase ±0,3° |
| σ a 20–250 km/h y cargas nominales | 0,12–0,45 m (Cossalter §2.5.7) | 0,16–0,38 m |
| Rigidez lateral parado | 100–250 kN/m (Cossalter §2.8) | 116 / 103 kN/m |
| Parado, 1 mm de desplazamiento | F<sub>y</sub> = C<sub>Fy</sub>·v | ±3 % |
| Masa de 125 kg sobre el neumático parado | ω = √(C<sub>Fy</sub>/m), ζ = k<sub>V,low0</sub>/(2√(C<sub>Fy</sub>m)) | ω ±0,1 %, ζ ±0,2 % (tests: ±1 % y ±3 %); sin amortiguamiento no decae |
| Escalón de camber | Sin retraso (Sharp §4.8) | F<sub>y</sub> y M<sub>z</sub> estacionarios en el primer paso |
| Condiciones constantes | Modelo estacionario | F<sub>y</sub>, M<sub>z</sub> ±0,1 % |

Limitaciones:

- Por encima de 250 km/h el ajuste cuadrático de Sharp extrapola: a 360 km/h da σ = 0,38 m delante y 0,59 m detrás.
- σ es la longitud lineal. El modelo totalmente no lineal (§7.2.3), en que σ baja con el deslizamiento, y la parte sin retraso de M<sub>z</sub> (§7.2.4) quedan fuera.
- El estado debe avanzar una vez por rueda y paso de física: llamar dos veces a `EvaluateTire` con el mismo estado lo avanza dos veces.

## Deslizamiento combinado (v0.8.0)

Al frenar o acelerar con deriva, cada fuerza pierde parte de su valor puro. Sharp et al. (2004, §4.4) usan las funciones de pérdida de la Fórmula Mágica, sin desplazamientos (neumático simétrico, r<sub>Bx3</sub> = 0):

- F<sub>x</sub> = G<sub>xα</sub>·F<sub>x0</sub>, G<sub>xα</sub> = cos[C<sub>xα</sub> atan(B<sub>xα</sub> α)], B<sub>xα</sub> = r<sub>Bx1</sub> cos[atan(r<sub>Bx2</sub> κ)] (ec. 23–24)
- F<sub>y</sub> = G<sub>yκ</sub>·F<sub>y0</sub>, G<sub>yκ</sub> = cos[C<sub>yκ</sub> atan(B<sub>yκ</sub> κ)], B<sub>yκ</sub> = r<sub>By1</sub> cos[atan{r<sub>By2</sub>(α − r<sub>By3</sub>)}] (ec. 25–26)
- M<sub>z</sub> = −t(α<sub>t,eq</sub>)·G<sub>yκ</sub>F<sub>y0,γ=0</sub> + M<sub>zr</sub>(α<sub>r,eq</sub>), con α<sub>t,eq</sub> = √(α² + (K<sub>xκ</sub>κ/K<sub>yα,γ=0</sub>)²)·sgn α y α<sub>r,eq</sub> = √((α + S<sub>Hr</sub>)² + (K<sub>xκ</sub>κ/K<sub>yα,γ=0</sub>)²)·sgn(α + S<sub>Hr</sub>) (ec. 27–31)

| Coeficiente | Valor | | Coeficiente | Valor |
|---|---|---|---|---|
| r<sub>Bx1</sub> | 13,476 | | r<sub>By1</sub> | 7,7856 |
| r<sub>Bx2</sub> | 11,354 | | r<sub>By2</sub> | 8,1697 |
| C<sub>xα</sub> | 1,1231 | | r<sub>By3</sub> | −0,05914 rad |
| | | | C<sub>yκ</sub> | 1,0533 |

Sharp et al. los ajustaron al 160/70 a 3 kN y γ = 0 con las medidas de Pacejka (2002), y según su §4.6 valen también para el 120/70 y el 180/55: los tres presets los llevan. M<sub>z</sub> no necesita coeficientes nuevos.

Decisiones:

- **Sin elipse de fricción.** Las funciones de pérdida sustituyen a la elipse provisional.
- **Funciones de pérdida limitadas a ≥ 0.** Con los coeficientes de Sharp, G<sub>xα</sub> se haría negativa por encima de ≈ 23° de deriva y F<sub>x</sub> cambiaría de signo; Sharp et al. dan ese límite como restricción.
- **M<sub>z</sub> sin el término s·F<sub>x</sub>** de Pacejka (11.E71), como Sharp et al.: los momentos se toman en el punto de contacto real. Nadie da los coeficientes s<sub>sz</sub> para neumáticos de moto.
- **Con relajación**, las funciones de pérdida y M<sub>z</sub> usan la deriva transitoria α′; κ no tiene retraso.
- **`TireOutput.IsSaturated`** pasa a significar que F<sub>x0</sub>(κ) o F<sub>y0</sub>(α, γ) han pasado su pico. Con C<sub>y</sub> &lt; 1 (los tres neumáticos) la curva lateral sin camber no tiene pico; con camber sí.

### Validación

![Validación del deslizamiento combinado](validacion_combinado.png)

Curvas generadas con el C# del paquete y el preset `Reference160_70`. Las de Pacejka se digitalizaron de las figuras vectoriales.

| Comprobación | Referencia | Resultado |
|---|---|---|
| F<sub>x</sub>(κ), α = −8, −5, −2, 0 y 2° | Ajuste MF de Pacejka, Fig. 11.31 | RMS 0,04–0,15 kN (picos de 2,6–3,4 kN) |
| F<sub>y</sub>(κ), mismas derivas | Ajuste MF de Pacejka, Fig. 11.31 | RMS 0,07–0,13 kN |
| F<sub>x</sub> y F<sub>y</sub> frente al ensayo | Medidas, Fig. 11.31 | RMS 0,05–0,25 kN, similar al propio ajuste de Pacejka (0,03–0,16 kN) |
| Signo de r<sub>By3</sub> | Medidas de F<sub>y</sub>(κ) | 0,09 kN RMS con el signo de Sharp; 0,26 kN con el contrario |
| M<sub>z</sub>(κ) con α = −2, −5 y −8° | Sharp et al., Fig. 15 (picos y mínimos) | 0,06 N·m RMS con E<sub>t</sub> = −0,29 |
| κ = 0 | Modelo puro | Idéntico (F<sub>y</sub>, M<sub>z</sub>) |

Notas sobre M<sub>z</sub>:

- **E<sub>t</sub> de Sharp a 3 kN.** Con la E<sub>t</sub> de la tabla III del 160/70 (que pasa de 1 a 3 kN, ver la sección de M<sub>z</sub> de la v0.6.0) no se puede reproducir la Fig. 15 de Sharp. Con E<sub>t</sub> = −0,29 constante sale con 0,06 N·m RMS en los seis valores leídos. Eso indica que Sharp no usó la E<sub>t</sub> de su tabla a 3 kN, lo que apoya la hipótesis de errata. El 120/70 y el 180/55 no tienen ese problema.
- **Frenando fuerte.** Las medidas de Pacejka (Fig. 11.32) se quedan en +15…+30 N·m al frenar con cualquier deriva; el modelo de Sharp, sin s·F<sub>x</sub>, se va a −8…−24 N·m cerca de κ ≈ −0,14 y tiende a 0. Pacejka avisa de que M<sub>z</sub> en frenada es difícil o imposible de modelar con precisión, y su propio ajuste (con s·F<sub>x</sub>) tampoco sigue bien las medidas. Es una limitación conocida del modelo.
- **Asimetrías.** El modelo es simétrico (S<sub>Hxα</sub> = 0, r<sub>Bx3</sub> = 0): no reproduce que, en las medidas, α = +2° frene algo más que α = 0°.

