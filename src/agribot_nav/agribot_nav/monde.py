"""Étape 1 : génère le monde Gazebo (verger, objets) et le robot. Appelé par simulation.launch.py."""
import json, os
import cv2
import numpy as np

RACINE = os.environ.get('AGRIBOT_ROOT', os.getcwd())         # défini par env.sh
_f = os.path.join(RACINE, 'data', 'site_actif')             # écrit par simulation.launch.py
SITE = os.environ.get('SITE') or (open(_f).read().strip() if os.path.exists(_f) else 'simple')   # simple ou complet
DATA = os.path.join(RACINE, 'data', SITE)
# nom : (x, y) -> sert UNIQUEMENT à vérifier les résultats, jamais à naviguer
OBJETS = {'tracteur': (12.6, 3.6), 'citerne': (12.6, -3.6), 'banc': (5.0, 6.6), 'cone': (2.0, -6.4),
          'refrigerateur': (-7.5, 2.9), 'table': (-6.2, -2.2), 'canape': (-2.8, 2.9), 'bibliotheque': (-2.6, -3.15)}
if SITE == 'simple':
    OBJETS = {'tracteur': (10.6, 1.6), 'citerne': (10.6, -2.0), 'banc': (5.0, 3.8), 'cone': (3.0, -3.4)}
STATION = (.6, 0, 0) if SITE == 'simple' else (-6, 0, 0)     # station de charge : départ des missions
# éclairage : (lumière du soleil, lumière ambiante, direction, couleur du ciel, brouillard)
LUMIERES = {'jour': (.8, .55, '-0.4 0.3 -0.9', '.55 .75 .95', 0),
            'soir': (.45, .25, '-0.9 -0.3 -0.25', '.85 .5 .3', 0),
            'brume': (.3, .5, '0.2 -0.5 -0.8', '.75 .77 .8', .09)}


def textures():
    """Dessine les textures (sol, feuillage, murs, affiches) et le fichier de matériaux Gazebo."""
    d = os.path.join(DATA, 'materiaux'); os.makedirs(d, exist_ok=True)
    if os.path.exists(d + '/agri.material'): return d      # déjà dessinées (supprimer data/materiaux pour refaire)
    r = np.random.default_rng(0)
    def bruit(n, couleur, force):
        b = sum(cv2.resize(r.normal(size=(k, k)), (n, n), interpolation=cv2.INTER_CUBIC) for k in (8, 32, 128, 512, n))
        return np.clip(np.array(couleur) + force * b[..., None], 0, 255).astype(np.uint8)
    img = {'sol': bruit(4096, (60, 95, 120), 12), 'carrelage': bruit(2048, (175, 185, 190), 4),
           'bois': cv2.resize(bruit(512, (60, 100, 150), 14)[:, :16], (512, 512))}
    for _ in range(150000):  # touffes d'herbe (le sol ne se répète pas, comme un vrai sol)
        x, y = r.integers(0, 4096, 2); v = int(r.integers(80, 170))
        cv2.line(img['sol'], (int(x), int(y)), (int(x + r.integers(-6, 7)), int(y - r.integers(4, 12))), (40, v, 60), 1)
    for k in range(0, 2048, 171):
        img['carrelage'][k:k+4] = 110; img['carrelage'][:, k:k+4] = 110
    for i in range(20):    # un feuillage différent par arbre
        f = np.full((512, 512, 3), (20, 50, 25), np.uint8)
        for _ in range(1500):
            c = (int(r.integers(20, 60)), int(r.integers(90, 190)), int(r.integers(40, 110)))
            cv2.ellipse(f, tuple(int(v) for v in r.integers(0, 512, 2)), (14, 7), int(r.integers(0, 180)), 0, 360, c, -1)
        img[f'feuilles{i}'] = f
    for i in range(10):    # affiches murales : repères visuels du bâtiment
        a = np.full((384, 512, 3), r.integers(120, 255, 3), np.uint8)
        for _ in range(14):
            p = tuple(int(v) for v in r.integers(30, 380, 2)); c = tuple(int(v) for v in r.integers(0, 255, 3))
            if r.random() < .5: cv2.circle(a, p, int(r.integers(15, 60)), c, -1)
            else: cv2.rectangle(a, p, (p[0] + int(r.integers(30, 120)), p[1] + int(r.integers(20, 90))), c, -1)
        cv2.putText(a, f'ZONE {i}', (60, 350), 0, 2.2, (0, 0, 0), 7)
        img[f'affiche{i}'] = a
    with open(d + '/agri.material', 'w') as fm:
        for n, im in img.items():
            cv2.imwrite(f'{d}/{n}.png', im)
            fm.write(f"""material Agri/{n}
{{
  technique
  {{
    pass
    {{
      ambient 1 1 1 1
      diffuse 1 1 1 1
      texture_unit
      {{
        texture {n}.png
        filtering trilinear
      }}
    }}
  }}
}}
""")
    return d


def materiau(m):
    if isinstance(m, str):
        d = os.path.join(DATA, 'materiaux')
        return f'<material><script><uri>file://{d}</uri><name>Agri/{m}</name></script></material>'
    c = ' '.join(map(str, m))
    return f'<material><ambient>{c} 1</ambient><diffuse>{c} 1</diffuse></material>'


def forme(nom, type_, dim, pos, mat, rpy=(0, 0, 0), solide=True):
    g = {'box': '<box><size>{} {} {}</size></box>', 'cyl': '<cylinder><radius>{}</radius><length>{}</length></cylinder>',
         'sph': '<sphere><radius>{}</radius></sphere>'}[type_].format(*dim)
    p = ' '.join(f'{v:.3f}' for v in (*pos, *rpy))
    s = f'<visual name="{nom}"><pose>{p}</pose><geometry>{g}</geometry>{materiau(mat)}</visual>'
    return s + (f'<collision name="c{nom}"><pose>{p}</pose><geometry>{g}</geometry></collision>' if solide else '')


def modele(nom, x, y, yaw, formes):
    corps = ''.join(forme(f'p{i}', *f) for i, f in enumerate(formes))
    return f'<model name="{nom}"><static>1</static><pose>{x} {y} 0 0 0 {yaw}</pose><link name="l">{corps}</link></model>'


def objets():
    R, N, B, J, G = (.8, .08, .05), (.05, .05, .05), (.1, .3, .8), (.95, .75, .05), (.85, .87, .9)
    h = np.pi / 2
    roue = lambda x, y, r: ('cyl', (r, .22), (x, y, r), N, (h, 0, 0))
    jante = lambda x, y, r: ('cyl', (r * .55, .24), (x, y, r), J, (h, 0, 0))
    F = {
     'tracteur': (h, [('box', (1.1, .5, .45), (.55, 0, .75), R), ('box', (.8, .8, .12), (-.4, 0, .75), R),
        ('box', (.75, .75, .06), (-.4, 0, 1.6), R), ('box', (.05, .6, .25), (1.11, 0, .75), N),
        *[('cyl', (.03, .85), (-.4 + a, b, 1.18), N) for a in (-.33, .33) for b in (-.33, .33)],
        ('cyl', (.04, .5), (.8, .15, 1.2), N), ('box', (.35, .4, .4), (-.5, 0, 1), N),
        *[f for y in (-.5, .5) for f in (roue(-.4, y, .5), jante(-.4, y, .5), roue(.85, y * .8, .28), jante(.85, y * .8, .28))]]),
     'citerne': (0, [('cyl', (.6, 1.3), (0, 0, .75), B), ('cyl', (.62, .06), (0, 0, .5), (.05, .15, .5)),
        ('cyl', (.62, .06), (0, 0, 1), (.05, .15, .5)), ('cyl', (.2, .15), (0, 0, 1.47), N)]),
     'banc': (0, [('box', (1.5, .4, .06), (0, 0, .45), 'bois'), ('box', (1.5, .06, .4), (0, .2, .75), 'bois'),
        *[('box', (.07, .36, .45), (x, 0, .22), N) for x in (-.6, .6)]]),
     'cone': (0, [('box', (.45, .45, .04), (0, 0, .02), (1, .35, 0)),
        *[('cyl', (.17 - .013 * i, .065), (0, 0, .07 + .065 * i), (1, 1, 1) if i in (4, 5, 8) else (1, .3, 0)) for i in range(11)]]),
     'refrigerateur': (0, [('box', (.7, .65, 1.7), (0, 0, .85), G), ('box', (.66, .03, .02), (0, -.33, 1.15), N),
        ('cyl', (.015, .4), (-.27, -.36, .85), (.3, .3, .3)), ('cyl', (.015, .3), (-.27, -.36, 1.4), (.3, .3, .3))]),
     'table': (0, [('box', (1.4, .8, .05), (0, 0, .72), 'bois'),
        *[('box', (.07, .07, .7), (x, y, .35), 'bois') for x in (-.62, .62) for y in (-.33, .33)]]),
     'canape': (0, [('box', (1.7, .75, .4), (0, 0, .22), (.15, .35, .6)), ('box', (1.7, .2, .5), (0, .3, .62), (.12, .3, .55)),
        *[('box', (.2, .75, .6), (x, 0, .3), (.12, .3, .55)) for x in (-.8, .8)],
        *[('box', (.65, .5, .1), (x, -.1, .46), (.2, .42, .7)) for x in (-.35, .35)]]),
    }
    r = np.random.default_rng(3)
    livres = [('box', (.05, .2, .26), (-.5 + .06 * i, -.03, z), tuple(np.round(r.uniform(.1, .9, 3), 2)))
              for z in (.2, .6, 1.0, 1.4) for i in range(18) if r.random() < .85]
    F['bibliotheque'] = (np.pi, [('box', (1.2, .03, 1.65), (0, .13, .82), 'bois'),
        *[('box', (1.2, .3, .04), (0, 0, z), 'bois') for z in (.04, .44, .84, 1.24, 1.64)],
        *[('box', (.04, .3, 1.65), (x, 0, .82), 'bois') for x in (-.6, .6)], *livres])
    return [modele(n, *OBJETS[n], yaw, f) for n, (yaw, f) in F.items() if n in OBJETS]


def verger():
    r = np.random.default_rng(1); out = []
    for i, y in enumerate((-1.2, 1.2) if SITE == 'simple' else (-3.6, -1.2, 1.2, 3.6)):
        for j, x in enumerate((2, 4, 6, 8) if SITE == 'simple' else (2, 4, 6, 8, 10)):
            f = [('cyl', (.07, .7), (0, 0, .35), 'bois')]
            t = f'feuilles{5 * i + j}'
            f += [('sph', (r.uniform(.25, .42),), (*r.uniform(-.22, .22, 2), r.uniform(.75, 1.25)), t) for _ in range(6)]
            f += [('sph', (.045,), (.45 * np.cos(a), .45 * np.sin(a), z), (.85, .05, .05), (0, 0, 0), False)
                  for a, z in zip(r.uniform(0, 6.28, 14), r.uniform(.6, 1.3, 14))]
            out.append(modele(f'pommier_{i}_{j}', round(x + r.uniform(-.15, .15), 2), round(y + r.uniform(-.1, .1), 2), 0, f))
    return out


def batiment():
    C = (.9, .86, .75); H = 2.2
    murs = [(-4.5, 3.6, 7.2, .1), (-4.5, -3.6, 7.2, .1), (-8.1, 0, .1, 7.2), (-.95, 2.15, .1, 2.9), (-.95, -2.15, .1, 2.9),
            (-4.5, 2.15, .1, 2.9), (-4.5, -2.15, .1, 2.9)]
    f = [('box', (l, w, H), (x, y, H / 2), C) for x, y, l, w in murs]
    f.append(('box', (7.2, 7.2, .01), (-4.5, 0, .004), 'carrelage', (0, 0, 0), False))
    aff = [(-6.3, 3.53, 0), (-3.9, 3.53, 0), (-6.8, -3.53, 0), (-5.2, -3.53, 0), (-8.03, 0, 1), (-8.03, -2, 1),
           (-4.43, 1.9, 1), (-4.57, -2, 1), (-1.02, -2, 1), (-.88, 2.2, 1)]
    for i, (x, y, v) in enumerate(aff):
        f.append(('box', (.03, .8, .6) if v else (.8, .03, .6), (x, y, .9), f'affiche{i}', (0, 0, 0), False))
    return [modele('batiment', 0, 0, 0, f)]


def cabane():
    """Site simple : une petite cabane avec des affiches remplace le bâtiment."""
    f = [('box', (1.5, 3, 1.8), (0, 0, .9), (.9, .86, .75))]
    for i, (x, y, v) in enumerate([(.76, .8, 1), (.76, -.8, 1), (0, 1.51, 0), (0, -1.51, 0), (-.76, 0, 1)]):
        f.append(('box', (.03, .8, .6) if v else (.8, .03, .6), (x, y, .8), f'affiche{i}', (0, 0, 0), False))
    return [modele('cabane', -1.8, 0, 0, f)]


def robot():
    """AgriBot agrandi (50 x 36 cm, 60 cm de haut). Même principe que le PFE : 2 roues motrices,
    roues folles à l'avant, ultrason HC-SR04 ; en plus, un mât avec une caméra RGB-D."""
    def iner(m, i): return f'<inertial><mass>{m}</mass><inertia><ixx>{i}</ixx><iyy>{i}</iyy><izz>{i}</izz></inertia></inertial>'
    N, V, G = (.05, .05, .05), (.1, .5, .15), (.6, .6, .6)
    roues = ''.join(f'''<link name="roue_{n}"><pose>-.1 {y} .1 -1.5708 0 0</pose>{iner(.5, .002)}
      {forme('pneu', 'cyl', (.1, .05), (0, 0, 0), N, solide=False)}{forme('jante', 'cyl', (.055, .054), (0, 0, 0), (.95, .75, .05), solide=False)}
      <collision name="c"><geometry><cylinder><radius>.1</radius><length>.05</length></cylinder></geometry>
      <surface><friction><ode><mu>1</mu><mu2>1</mu2></ode></friction></surface></collision></link>
      <joint name="j_{n}" type="revolute"><parent>base</parent><child>roue_{n}</child><axis><xyz>0 0 1</xyz></axis></joint>'''
      for n, y in (('g', .2), ('d', -.2)))
    folles = ''.join(f'''{forme(f'folle{i}', 'sph', (.04,), (.19, y, -.11), G, solide=False)}
      <collision name="cf{i}"><pose>.19 {y} -.11 0 0 0</pose><geometry><sphere><radius>.04</radius></sphere></geometry>
      <surface><friction><ode><mu>0</mu><mu2>0</mu2></ode></friction></surface></collision>''' for i, y in enumerate((.1, -.1)))
    x, y, _ = STATION
    return f'''<model name="agribot"><pose>{x} {y} 0.002 0 0 0</pose><link name="base"><pose>0 0 .15 0 0 0</pose>{iner(7, .15)}
    {forme('chassis', 'box', (.5, .34, .13), (0, 0, .01), V)}
    {forme('panneau', 'box', (.28, .3, .015), (-.08, 0, .085), (.05, .1, .35), solide=False)}
    {forme('mat', 'cyl', (.015, .38), (.17, 0, .26), G, solide=False)}
    {forme('cam', 'box', (.04, .14, .04), (.18, 0, .45), N, solide=False)}
    {forme('sonar', 'box', (.02, .08, .03), (.25, 0, .03), G, solide=False)}{folles}
    <sensor name="rgbd" type="depth"><pose>.21 0 .45 0 0 0</pose><update_rate>{5 if SITE == 'simple' else 10}</update_rate><always_on>1</always_on>
      <camera><horizontal_fov>1.5708</horizontal_fov><image><width>480</width><height>360</height><format>R8G8B8</format></image>
      <clip><near>.08</near><far>12</far></clip></camera>
      <plugin name="camera" filename="libgazebo_ros_camera.so"><camera_name>camera</camera_name><frame_name>camera</frame_name><min_depth>.08</min_depth><max_depth>12</max_depth></plugin></sensor>
    <sensor name="hcsr04" type="ray"><pose>.265 0 .03 0 0 0</pose><update_rate>15</update_rate><always_on>1</always_on>
      <ray><scan><horizontal><samples>9</samples><min_angle>-.13</min_angle><max_angle>.13</max_angle></horizontal></scan>
      <range><min>.02</min><max>4</max></range></ray>
      <plugin name="ultrason" filename="libgazebo_ros_ray_sensor.so"><ros><remapping>~/out:=ultrason</remapping></ros>
      <output_type>sensor_msgs/LaserScan</output_type><frame_name>ultrason</frame_name></plugin></sensor>
    </link>{roues}
    <plugin name="diff" filename="libgazebo_ros_diff_drive.so"><update_rate>30</update_rate><left_joint>j_g</left_joint><right_joint>j_d</right_joint>
      <wheel_separation>.4</wheel_separation><wheel_diameter>.2</wheel_diameter><max_wheel_torque>6</max_wheel_torque>
      <max_wheel_acceleration>1.5</max_wheel_acceleration><publish_odom>true</publish_odom><publish_odom_tf>true</publish_odom_tf>
      <odometry_source>1</odometry_source><odometry_frame>odom</odometry_frame><robot_base_frame>base</robot_base_frame></plugin></model>'''


def generer(lum='jour', vitesse=1.0, chemin=None):
    s, a, d, ciel, fog = LUMIERES[lum]; textures()
    brume = f'<fog><type>exp</type><color>{ciel} 1</color><density>{fog}</density></fog>' if fog else ''
    sol = f'''<model name="sol"><static>1</static><link name="l"><collision name="c"><geometry><plane><normal>0 0 1</normal><size>44 44</size></plane></geometry></collision>
      <visual name="v"><cast_shadows>0</cast_shadows><geometry><plane><normal>0 0 1</normal><size>44 44</size></plane></geometry>{materiau('sol')}</visual></link></model>'''
    txt = f'''<?xml version="1.0"?><sdf version="1.6"><world name="verger">
    <physics type="ode"><max_step_size>.002</max_step_size><real_time_factor>{vitesse}</real_time_factor><real_time_update_rate>{500 * vitesse}</real_time_update_rate></physics>
    <scene><ambient>{a} {a} {a} 1</ambient><background>{ciel} 1</background><shadows>{int(SITE != 'simple')}</shadows>{brume}</scene>
    <light type="directional" name="soleil"><cast_shadows>{int(SITE != 'simple')}</cast_shadows><pose>0 0 10 0 0 0</pose><diffuse>{s} {s} {s * (.6 if lum == 'soir' else .95)} 1</diffuse><specular>.1 .1 .1 1</specular><direction>{d}</direction></light>
    <gui><camera name="vue"><pose>{'5 -9 8 0 .72 1.57' if SITE == 'simple' else '-6 -14 13 0 .75 .95'}</pose></camera></gui>
    <plugin name="etat" filename="libgazebo_ros_state.so"/>
    {sol}{''.join((cabane() if SITE == 'simple' else batiment()) + objets() + verger())}{robot()}</world></sdf>'''
    chemin = chemin or os.path.join(DATA, f'verger_{lum}.world')
    open(chemin, 'w').write(txt)
    json.dump(OBJETS, open(os.path.join(DATA, 'verite_terrain.json'), 'w'), indent=1)
    return chemin

