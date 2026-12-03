"""Genera las mallas del chasis y de la rueda loca del prototipo armado.

Parte de la malla del diseño de referencia (base_link.STL) y reubica sus piezas
según la disposición real del prototipo:
- placas a 5, 10,5 y 16 cm del suelo (cara inferior), centradas 2,75 cm detrás del eje;
- motores debajo de la Base, en el eje de las ruedas;
- batería sobre la Base; electrónica sobre el Medio. El LiDAR, con su propia base, va directo sobre el Tope.

Uso: python3 docs/modelo/generar_mallas_prototipo.py
"""
import os
import numpy as np
import trimesh

RAIZ = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
MALLAS = os.path.join(RAIZ, "src", "bumperbot_description", "meshes")

RADIO_RUEDA = 0.033
X_PLACAS = -0.0275
FONDO_BASE = 0.050 - RADIO_RUEDA
FONDO_MEDIO = 0.105 - RADIO_RUEDA
FONDO_TOPE = 0.160 - RADIO_RUEDA
ESPESOR = 0.010

FONDO_REF = {"base": -0.024, "medio": 0.023, "tope": 0.070}
FONDO_NUEVO = {"base": FONDO_BASE, "medio": FONDO_MEDIO, "tope": FONDO_TOPE}


def mover(malla, dx, dz):
    m = malla.copy()
    m.apply_translation([dx, 0.0, dz])
    return m


def cilindro(radio, x, y, z0, z1, eje="z"):
    c = trimesh.creation.cylinder(radius=radio, height=z1 - z0, sections=24)
    if eje == "y":
        c.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))
        c.apply_translation([x, (z0 + z1) / 2, y])
        return c
    c.apply_translation([x, y, (z0 + z1) / 2])
    return c


def caja(lx, ly, lz, x, y, z0):
    b = trimesh.creation.box(extents=[lx, ly, lz])
    b.apply_translation([x, y, z0 + lz / 2])
    return b


def nivel(parte):
    (x0, y0, z0), (x1, y1, z1) = parte.bounds
    if len(parte.faces) > 20000:
        for nombre, fondo in FONDO_REF.items():
            if abs(z0 - fondo) < 0.004:
                return "placa_" + nombre
    if (x1 - x0) < 0.008 and (y1 - y0) < 0.008 and (z1 - z0) > 0.03:
        return "separador"
    if z0 < -0.0245:
        return "bajo_base"
    if z0 < 0.0225:
        return "motor" if (x1 - x0) < 0.03 else "soporte_ref"
    if z0 < 0.069:
        return "medio"
    return "tope"


def chasis():
    """Devuelve las piezas del chasis agrupadas por material."""
    ref = trimesh.load(os.path.join(MALLAS, "base_link.STL"))
    grupos = {"placas": [], "separadores": [], "motores": [], "electronica": [], "bateria": []}
    separadores = []
    for parte in ref.split(only_watertight=False):
        n = nivel(parte)
        if n.startswith("placa_"):
            cual = n[len("placa_"):]
            grupos["placas"].append(mover(parte, X_PLACAS, FONDO_NUEVO[cual] - FONDO_REF[cual]))
        elif n == "motor":
            grupos["motores"].append(parte)
        elif n == "medio":
            grupos["electronica"].append(mover(parte, X_PLACAS, FONDO_MEDIO - FONDO_REF["medio"]))
        elif n == "tope":
            grupos["electronica"].append(mover(parte, X_PLACAS, FONDO_TOPE - FONDO_REF["tope"]))
        elif n == "separador":
            separadores.append(parte)

    for s in separadores:
        (x0, y0, z0), (x1, y1, _) = s.bounds
        x, y = (x0 + x1) / 2 + X_PLACAS, (y0 + y1) / 2
        if z0 < 0.0:
            grupos["separadores"].append(cilindro(0.003, x, y, FONDO_BASE + ESPESOR, FONDO_MEDIO))
        else:
            grupos["separadores"].append(cilindro(0.003, x, y, FONDO_MEDIO + ESPESOR, FONDO_TOPE))

    for y in (-0.045, 0.045):
        grupos["motores"].append(caja(0.024, 0.030, FONDO_BASE - 0.012, 0.0, y, 0.012))

    grupos["bateria"].append(caja(0.045, 0.130, 0.029, X_PLACAS, 0.0, FONDO_BASE + ESPESOR))
    return {k: trimesh.util.concatenate(v) for k, v in grupos.items()}


def rueda_loca():
    altura_origen = RADIO_RUEDA - 0.0275
    piezas = [
        cilindro(0.020, 0.0, 0.0, -0.0075, 0.0075, eje="y"),
        caja(0.030, 0.026, 0.020, 0.0, 0.0, 0.020 - altura_origen + 0.008),
        caja(0.040, 0.040, 0.003, 0.0, 0.0, 0.050 - altura_origen - 0.003),
    ]
    piezas[0].apply_translation([0.0, 0.0, 0.020 - altura_origen])
    return trimesh.util.concatenate(piezas)


if __name__ == "__main__":
    for nombre, malla in chasis().items():
        malla.export(os.path.join(MALLAS, f"chasis_{nombre}.STL"))
        print(nombre, np.round(malla.bounds, 4).tolist(), len(malla.faces), "caras")
    r = rueda_loca()
    r.export(os.path.join(MALLAS, "caster_prototipo.STL"))
    print("rueda loca", np.round(r.bounds, 4).tolist())
