# Geometría de contacto del neumático de moto

## Fuentes

- Sharp, R. S., Evangelou, S. y Limebeer, D. J. N. (2004). *Advances in the modelling of motorcycle dynamics*. Multibody System Dynamics, 12(3), 251–283. §3 (procedimiento de contacto), §4.3 (radios de corona), tabla A.V (rigidez radial).
- Cossalter, V. (2006). *Motorcycle Dynamics* (2.ª ed.). §1.6–1.7 (modelo toroidal, desplazamiento del contacto), §5.11 ej. 18 (rigidez radial 130 kN/m), §5.13.2 (amortiguamiento radial despreciable).
- Pacejka, H. B. (2006). *Tyre and Vehicle Dynamics* (2.ª ed.). §11.2.1 ec. 11.5 (altura con radio de corona), ec. 11.60 (momento de vuelco del disco fino), §8.3.1 y §10.1.5 (radio efectivo de rodadura, η ≈ 0,3), ec. 11.E68 (carga normal lineal).

## Modelo

El neumático es un **toro**. La circunferencia de los centros de corona tiene radio R<sub>0</sub> − r<sub>c</sub> en el plano de la rueda, y la sección transversal es un círculo de radio r<sub>c</sub> (radio de corona).

Procedimiento (`TireContact.Solve`, Sharp et al., 2004, §3). Datos de entrada: centro de la rueda A, eje de la rueda s (hacia la derecha), punto P<sub>0</sub> y normal n del suelo.

1. Dirección radial hacia el suelo en el plano de la rueda: r̂ = normalizar(−n + (n·s)·s).
2. Centro de corona: C = A + (R<sub>0</sub> − r<sub>c</sub>)·r̂.
3. Altura de C sobre el suelo: h<sub>C</sub> = (C − P<sub>0</sub>)·n. Deflexión: ρ = r<sub>c</sub> − h<sub>C</sub>. Hay contacto si ρ > 0.
4. Punto de contacto (sobre el suelo, en la vertical de C): G = C − h<sub>C</sub>·n.
5. Ejes del neumático: y (derecha) = s proyectado sobre el suelo; x (delante) = y × arriba con la regla de Unity (`Vector3.Cross(right, normal)`); z = −n.
6. Camber: sin γ = −s·n, positivo con la parte superior de la rueda inclinada a la derecha.

## Relaciones escalares (`MotorcycleTireContact`)

| Magnitud | Fórmula | Referencia |
|---|---|---|
| Carga normal | F<sub>z</sub> = máx(0, k<sub>z</sub>·ρ + c<sub>z</sub>·dρ/dt) | Pacejka 11.E68 |
| Radio efectivo de rodadura | r<sub>e</sub> = (R<sub>0</sub> − r<sub>c</sub>) + r<sub>c</sub>·cos γ − η·ρ | Cossalter §1.6 (toro) + Pacejka §8.3.1 (η) |
| Altura del centro de la rueda | h = (R<sub>0</sub> − r<sub>c</sub>)·cos γ + r<sub>c</sub> − ρ | Pacejka ec. 11.5, Cossalter §1.7.1 |
| Desplazamiento lateral del contacto | r<sub>c</sub>·tan γ, hacia el lado de la inclinación | Pacejka ec. 11.60 |

## Momento de vuelco

Con un disco fino, Pacejka añade M<sub>x</sub> = −r<sub>c</sub>·F<sub>z</sub>·tan γ (ec. 11.60). **Con el modelo toroidal no hay que añadirlo**: si las fuerzas se aplican en el punto de contacto real G, el momento aparece solo, porque G está desplazado r<sub>c</sub>·tan γ respecto al plano de la rueda (Sharp et al., 2004, §3).

## Velocidad para κ y α

Sharp et al. (2004, §3) recomiendan calcular el deslizamiento con la velocidad del **centro de corona C** y no con la del punto de contacto. Al cambiar el camber, el punto de contacto se desplaza por el flanco del neumático, y esa velocidad lateral no es deslizamiento real. En Unity: `rigidbody.GetPointVelocity(state.CrownCenter)`.

## Presets

| Preset | R<sub>0</sub> | r<sub>c</sub> | k<sub>z</sub> | c<sub>z</sub> | η |
|---|---|---|---|---|---|
| `Front120_70Geometry` | 0,300 m | 0,06 m | 130 kN/m | 0 | 0,3 |
| `Rear180_55Geometry` | 0,315 m | 0,09 m | 141 kN/m | 0 | 0,3 |

- **R<sub>0</sub>:** se obtiene de la designación del neumático: radio de llanta (17″/2) + perfil × anchura. Coincide con los radios del ejemplo 6 de Cossalter (§3.4.1): 0,30 y 0,32 m.
- **η = 0,3:** es el valor que da Pacejka para un neumático radial de coche (§10.1.5, tabla de la pág. 500). No hay dato publicado para moto en las fuentes usadas.
