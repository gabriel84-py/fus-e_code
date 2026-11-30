# -*- mode: python ; coding: utf-8 -*-
# Compile toutes les demos LUNATIK dans UN seul dossier (mode onedir) :
# les .exe partagent le meme dossier _internal, donc pas de copie en double.
# Lancement : pyinstaller --noconfirm demos.spec

DEMOS = [
    # (fichier sans .py, fenetre console ?)
    ("general", False),
    ("detect-apo", False),
    ("fuasse-apogee", False),
    ("derive-biais", False),
    ("bruit-baro", False),
    ("angle-cale", False),
    ("chute-libre", False),
    ("sido", False),
    ("simu", True),
    ("cartes", True),
]

INUTILES = ["PyQt5", "PyQt6", "PySide2", "PySide6", "IPython", "jupyter",
            "pandas", "scipy", "pytest"]

morceaux = []
for nom, console in DEMOS:
    a = Analysis([nom + ".py"], pathex=["."], excludes=INUTILES)
    pyz = PYZ(a.pure)
    exe = EXE(pyz, a.scripts, [], exclude_binaries=True, name=nom,
              console=console, upx=False)
    morceaux += [exe, a.binaries, a.datas]

coll = COLLECT(*morceaux, name="demos-LUNATIK", upx=False)
