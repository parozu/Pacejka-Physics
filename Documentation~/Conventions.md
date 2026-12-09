# Convenciones de ejes y signos

Pacejka Physics usa la convención **"SAE adaptada"** del libro de referencia:

> Pacejka, H. B. (2006). *Tyre and Vehicle Dynamics* (2.ª ed.). Butterworth-Heinemann.
> Apéndice 1 (pág. 612), §2.2 (págs. 63–70) y §11.2 (págs. 519–529).

## Ejes de contacto del neumático

Origen en el centro de contacto C (intersección del plano de la rueda, el suelo y el plano vertical que contiene el eje de la rueda).

| Eje | Dirección |
|---|---|
| **x** | Hacia delante, a lo largo de la intersección del plano de la rueda con el suelo |
| **y** | Hacia la **derecha**, sobre el suelo |
| **z** | Hacia **abajo**, normal al suelo |

El sistema es dextrógiro (mano derecha). Las rotaciones positivas siguen la regla de la mano derecha:
- alrededor de **x**: inclinarse a la derecha;
- alrededor de **y**: levantar el morro;
- alrededor de **z**: girar a la derecha.

## Magnitudes de entrada

| Magnitud | Definición | Signo | Referencia |
|---|---|---|---|
| Carga Fz | Fuerza normal del suelo sobre la rueda | > 0 con la rueda apoyada | §2.2, ec. 2.1 |
| Deslizamiento κ | κ = −Vsx / Vx = (Ω·Re − Vx) / Vx | > 0 al traccionar, < 0 al frenar, −1 bloqueada | §2.2, ec. 2.4–2.5 |
| Ángulo de deriva α | tan α = −Vy / Vx | Vy > 0 (derrape a la derecha) ⇒ α < 0 | §2.2, ec. 2.10 |
| Camber γ | Ángulo entre el plano de la rueda y la normal al suelo | > 0 con la parte superior inclinada a la derecha | §11.2.2, ec. 11.14 |

En el modelo estacionario, κ y α usan `max(|Vx|, DefaultMinSpeedMps)` como denominador para evitar divisiones por cero cerca del reposo. Con relajación (v0.7.0), α se sustituye por el ángulo transitorio α′ y no necesita velocidad mínima; κ la sigue usando.

| Estado | Definición | Signo | Referencia |
|---|---|---|---|
| Deflexión lateral v<sub>α</sub> | Desplazamiento del punto de contacto respecto a la llanta | > 0 con el contacto a la derecha de la llanta; F<sub>y</sub> ≈ C<sub>Fy</sub>·v<sub>α</sub> en reposo | §7.2.1, ec. 7.5 y 7.7 |
| Deriva transitoria α′ | tan α′ = v<sub>α</sub>/σ<sub>α</sub> | Mismo signo que α en régimen estacionario | §7.2.1, ec. 7.14 |

## Fuerzas de salida

| Magnitud | Signo |
|---|---|
| Fx | > 0 hacia delante (tracción), < 0 hacia atrás (frenada). Crece con κ |
| Fy | > 0 hacia la derecha. Crece con α y con γ: una moto inclinada a la derecha recibe empuje hacia la derecha (ec. 11.29: Fy = C_Fα·α + C_Fγ·γ) |
| Mz | Momento alrededor de z (abajo): > 0 gira la rueda a la derecha. Con α > 0 es negativo y tiende a reducir la deriva (Fig. 11.32) |
| My | Resistencia a la rodadura sobre el eje de la rueda, con el signo de Ω (> 0 rodando hacia delante): siempre se opone al giro. Se suma a I·dΩ/dt |

## Relación con Unity

Unity es levógiro con **x derecha, y arriba, z delante**. Para un sistema local de Unity alineado con el contacto (z delante sobre el suelo, y según la normal):

| Ejes del neumático | Desde Unity |
|---|---|
| x (delante) | +z |
| y (derecha) | +x |
| z (abajo) | −y |

- **Vectores normales** (posición, velocidad, fuerza): (x, y, z)<sub>neumático</sub> = (z, x, −y)<sub>Unity</sub>.
- **Vectores angulares** (velocidad angular, momentos): además cambian de signo, porque el sentido de giro se define con la mano izquierda en Unity y con la derecha en los ejes del neumático. (x, y, z)<sub>neumático</sub> = (−z, −x, y)<sub>Unity</sub>.

Ejemplos:
- En Unity, `Quaternion.Euler(0, 0, -30)` inclina la rueda a la derecha. Su velocidad angular (0, 0, −1) equivale a +1 alrededor de x en ejes del neumático.
- En Unity, girar a la derecha es rotación positiva alrededor de y. En ejes del neumático es rotación positiva alrededor de z.

Las funciones `TireAxes.FromUnity`, `ToUnity`, `AngularFromUnity` y `AngularToUnity` (ensamblado `Parozu.PacejkaPhysics.Unity`) hacen estas conversiones. Los tests `TireAxesTests` comprueban que v = ω × r da el mismo vector físico calculado en cualquiera de los dos sistemas.
