# Modelo de neumático de moto (`MotorcycleTireModel`)

## Fuentes

- **Ecuaciones y coeficientes:** Sharp, R. S., Evangelou, S. y Limebeer, D. J. N. (2004). *Advances in the modelling of motorcycle dynamics*. Multibody System Dynamics, 12(3), 251–283. §4.1, §4.2 y §4.5; tablas I y II.
- **Formulación de referencia:** Pacejka, H. B. (2006). *Tyre and Vehicle Dynamics* (2.ª ed.). §11.6.1, ec. 11.E9–11.E32.
- **Datos de validación:** Pacejka (2006), Fig. 11.31 (pág. 584): neumático 160/70 ZR17 medido en el Delft Tyre Test Trailer.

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

**Deslizamiento combinado (provisional hasta la v0.6.0):** F<sub>x0</sub> y F<sub>y0</sub> se limitan a la elipse (F<sub>x</sub>/D<sub>x</sub>)² + (F<sub>y</sub>/D<sub>y</sub>)² ≤ 1.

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
