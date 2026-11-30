# derive-biais.py - LUNATIK, fil rouge de l'oral : la derive de l'accelerometre
#
# Programme de SECOURS pour la derive du fil rouge (carte B), en attendant
# (ou a la place de) celui de Sido.
#
# Ce qu'il montre : la carte B est posee IMMOBILE des la diapo 1. Le programme
# calcule son altitude avec l'accelerometre SEUL, en integrant deux fois,
# exactement comme le ferait la fusee sans barometre :
#     a(t) -> v(t) = integrale de a -> h(t) = integrale de v
# On retire le biais mesure au depart, mais il reste toujours une petite erreur
# b sur ce biais. Integree deux fois, elle donne h = b.t^2 / 2 : quelques
# millimetres par seconde carree suffisent pour des centaines de metres en
# 20 min. A cote, l'altitude du barometre de la MEME carte reste vers 0.
# "L'accelerometre est une bonne horloge mais une mauvaise regle."
#
# Le calcul est fait sur le PC, a partir des trois axes bruts envoyes par la
# carte (code.py = demo_usb.py, 17 colonnes, meme ordre que le journal SD).
# Il ne depend donc PAS du reglage RECALAGE_BIAIS de la carte, ni de son
# Kalman. La carte peut etre posee debout ou a plat : on integre l'acceleration
# le long de la verticale, mesuree pendant les 3 s de calibration.
#
# Temps : on utilise l'horodatage de la CARTE (colonne 0), pas l'horloge du PC.
# Si des lignes se perdent, le trou est integre avec la bonne duree.
#
# Installation : pip install pyserial          (cartes.py dans le meme dossier)
# Lancement    : python derive-biais.py        (port trouve tout seul, carte B)
#                python derive-biais.py COM5   (Windows, port impose)
# Touches      : V      = reveler / cacher les resultats
#                Espace = figer l'affichage (la MESURE CONTINUE derriere)
#                R puis R (dans les 2 s) = tout recommencer : la carte refait son
#                         recalage (zero du barometre, biais, Kalman) sans etre
#                         debranchee, puis nouvelle calibration de 3 s ici
#                F11    = plein ecran oui/non, Echap = quitter
#
# Chaque seance est enregistree dans le dossier "journaux" a cote de ce
# fichier (derive_AAAAMMJJ_HHMMSS.csv) : preuve et rejeu possibles.
#
# ATTENTION : ce programme et fausses_apogees.py lisent tous les deux la
# carte B. Un seul des deux peut l'ouvrir a la fois (port exclusif) : le
# second affiche "deja utilise par un autre programme".

import math
import os
import sys
import time
import tkinter as tk
import tkinter.font as tkfont
from collections import deque

import serial

import cartes                    # choix de la carte A ou B, port exclusif

CARTE = "B"                      # carte du fil rouge (numeros dans cartes.py)

# position des colonnes dans une trame (meme ordre que le journal SD)
NB_COLONNES = 17
COL_T = 0
COL_A = (2, 3, 4)                # a_lat1, a_lat2, a_long (m/s2)
COL_ALT_BARO = 10

CALIB_S = 3.0                    # duree de la calibration, carte immobile
CALIB_MIN_MESURES = 40           # au moins ~1,3 s de mesures a 32 Hz
SEUIL_IMMOBILE = 0.15            # m/s2 : ecart-type max d'un axe (comme code.py)
G_MIN, G_MAX = 8.8, 10.8         # norme plausible au repos (sinon capteur fou)
TROU_S = 0.5                     # au-dela, on compte un "trou" (lignes perdues)
LISSAGE_BARO_S = 1.0             # moyenne glissante du baro pour le gros chiffre
PAS_TRACE_S = 0.5                # un point de courbe toutes les 0,5 s
BIAIS_APRES_S = 30.0             # biais equivalent affiche seulement apres 30 s
DOUBLE_R_S = 2.0                 # delai pour confirmer "tout recommencer"

DOSSIER_JOURNAUX = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                "journaux")

# ---- etat du programme -------------------------------------------------------
port_serie = None
tampon = ""
t_dernier_essai = 0.0
demarre = False                  # True une fois le choix fait
caches = True                    # choisi sur l'ecran de depart
fige = False                     # affichage fige (la mesure continue)
t_premier_r = 0.0                # pour la double frappe de R
message_special = ""             # message temporaire (calibration ratee...)
t_message_special = 0.0
attente_recal = 0.0              # heure (PC) jusqu'a laquelle on attend "#RECAL"

journal = None                   # fichier CSV de la seance
t_dernier_flush = 0.0


class Derive:
    """Double integration de l'accelerometre, carte immobile.

    Phase 1 (calibration, CALIB_S secondes) : on mesure le vecteur moyen m
    de l'accelerometre. Au repos il vaut g vers le haut : u = m / |m| donne la
    verticale, b = |m| le "zero" (biais compris), alt0 le zero du barometre.
    Phase 2 : a chaque mesure, a_v = a.u - b, puis on integre deux fois.
    """

    def __init__(self):
        self.recommencer()

    def recommencer(self):
        self.calib = []          # (t, ax, ay, az, alt) pendant la calibration
        self.calibree = False
        self.u = (0.0, 0.0, 1.0)
        self.b = 9.81
        self.alt0 = 0.0
        self.t0 = 0.0            # instant (carte) de la fin de calibration
        self.t_prec = None       # instant de la mesure precedente
        self.a_prec = 0.0        # acceleration verticale precedente
        self.v = 0.0             # vitesse integree (m/s)
        self.h = 0.0             # altitude integree (m)
        self.duree = 0.0         # temps depuis la fin de calibration (s)
        self.nb_mesures = 0
        self.nb_trous = 0
        self.baro = deque()      # (t, alt relative) sur LISSAGE_BARO_S
        self.points = []         # (t en s, h acc, alt baro lissee) pour la courbe
        self.t_dernier_point = -1e9

    # -- calibration ------------------------------------------------------------
    def ajouter_calibration(self, t, a, alt):
        """Retourne un message si la calibration est ratee, sinon None."""
        if self.calib and t - self.calib[0][0] >= CALIB_S:
            return self.finir_calibration(t, a, alt)
        self.calib.append((t, a[0], a[1], a[2], alt))
        return None

    def finir_calibration(self, t, a, alt):
        n = len(self.calib)
        if n < CALIB_MIN_MESURES:
            self.calib = []
            return "Pas assez de mesures pendant la calibration : on recommence"
        moy = [sum(c[k] for c in self.calib) / n for k in (1, 2, 3)]
        ecarts = [math.sqrt(sum((c[k] - moy[k - 1]) ** 2 for c in self.calib) / (n - 1))
                  for k in (1, 2, 3)]
        norme = math.sqrt(sum(m * m for m in moy))
        if max(ecarts) > SEUIL_IMMOBILE:
            self.calib = []
            return "La carte a bougé pendant la calibration : on recommence"
        if not G_MIN <= norme <= G_MAX:
            self.calib = []
            return (f"Norme au repos de {norme:.2f} m/s² au lieu de 9,8 : "
                    "accéléromètre à vérifier")
        self.u = tuple(m / norme for m in moy)
        self.b = norme
        self.alt0 = sum(c[4] for c in self.calib) / n
        self.calibree = True
        self.calib = []
        # la mesure qui termine la calibration devient le point de depart
        self.t0 = t
        self.t_prec = t
        self.a_prec = self.acceleration_verticale(a)
        self.baro.append((0.0, alt - self.alt0))
        self.ajouter_point(0.0)
        return None

    # -- mesure -----------------------------------------------------------------
    def acceleration_verticale(self, a):
        return a[0] * self.u[0] + a[1] * self.u[1] + a[2] * self.u[2] - self.b

    def ajouter_mesure(self, t, a, alt):
        """Une ligne de la carte. Retourne un message ou None."""
        if self.t_prec is not None and t < self.t_prec - 1e-3:
            # l'horloge de la carte est repartie de 0 : elle a redemarre
            self.recommencer()
            self.calib.append((t, a[0], a[1], a[2], alt))
            return "La carte a redémarré : nouvelle calibration, ne pas la toucher"
        if not self.calibree:
            if self.calib and t < self.calib[-1][0] - 1e-3:
                self.calib = []                 # redemarrage pendant la calibration
            elif self.calib and t <= self.calib[-1][0]:
                return None                     # mesure en double
            return self.ajouter_calibration(t, a, alt)

        dt = t - self.t_prec
        if dt <= 0:
            return None                         # mesure en double
        if dt > TROU_S:
            self.nb_trous += 1                  # integre quand meme, bonne duree
        a_v = self.acceleration_verticale(a)
        # acceleration supposee lineaire entre deux mesures : formules exactes
        self.h += self.v * dt + (2.0 * self.a_prec + a_v) * dt * dt / 6.0
        self.v += (self.a_prec + a_v) * dt / 2.0
        self.a_prec = a_v
        self.t_prec = t
        self.duree = t - self.t0
        self.nb_mesures += 1

        self.baro.append((self.duree, alt - self.alt0))
        while self.baro and self.duree - self.baro[0][0] > LISSAGE_BARO_S:
            self.baro.popleft()
        if self.duree - self.t_dernier_point >= PAS_TRACE_S:
            self.ajouter_point(self.duree)
        ecrire_journal(self.duree, a_v, self.v, self.h, alt - self.alt0)
        return None

    def ajouter_point(self, t_rel):
        self.points.append((t_rel, self.h, self.baro_lisse()))
        self.t_dernier_point = t_rel

    def baro_lisse(self):
        if not self.baro:
            return 0.0
        return sum(x[1] for x in self.baro) / len(self.baro)

    def biais_equivalent(self):
        """b tel que h = b.t^2 / 2 (m/s2), ou None si trop tot."""
        if self.duree < BIAIS_APRES_S:
            return None
        return 2.0 * self.h / self.duree ** 2


derive = Derive()


# ---- journal CSV -------------------------------------------------------------
def ouvrir_journal():
    global journal
    try:
        os.makedirs(DOSSIER_JOURNAUX, exist_ok=True)
        nom = time.strftime("derive_%Y%m%d_%H%M%S.csv")
        journal = open(os.path.join(DOSSIER_JOURNAUX, nom), "w", encoding="utf-8")
        journal.write("t_s,a_verticale_ms2,v_ms,h_accel_m,alt_baro_m\n")
    except OSError:
        journal = None                          # pas de journal, la demo continue


def ecrire_journal(t, a_v, v, h, alt):
    global journal
    if journal is None:
        return
    try:
        journal.write(f"{t:.6f},{a_v:.6f},{v:.6f},{h:.6f},{alt:.4f}\n")
    except OSError:
        journal = None


def noter_journal(texte):
    if journal is not None:
        try:
            journal.write("# " + texte + "\n")
        except OSError:
            pass


# ---- lecture de la carte ----------------------------------------------------
def connecter():
    """Cherche la carte (au plus deux fois par seconde) et ouvre son port."""
    global port_serie, tampon, t_dernier_essai
    if time.monotonic() - t_dernier_essai < 0.5:
        return
    t_dernier_essai = time.monotonic()
    nom = cartes.trouver_port(CARTE)
    if nom is not None:
        port_serie = cartes.ouvrir(nom)
        tampon = ""
    message_etat.config(text=cartes.message)


def nombre_fini(texte):
    x = float(texte)
    if not math.isfinite(x):
        raise ValueError
    return x


def traiter_ligne(ligne):
    global attente_recal
    reponse = cartes.reponse_recalage(ligne)
    if reponse is not None:
        attente_recal = 0.0
        derive.recommencer()                    # calibration sur le nouveau zero
        annoncer(reponse + " ; calibration de 3 s, ne pas toucher la carte")
        noter_journal("recalage de la carte : " + ligne.strip())
        return
    if time.monotonic() < attente_recal:
        return                                  # mesures d'avant le recalage
    champs = ligne.strip().split(",")
    if len(champs) != NB_COLONNES:
        return                                  # message "#..." de la carte
    try:
        t = nombre_fini(champs[COL_T])
        a = tuple(nombre_fini(champs[k]) for k in COL_A)
        alt = nombre_fini(champs[COL_ALT_BARO])
    except ValueError:
        return                                  # ligne d'en-tete ou abimee
    etait_calibree = derive.calibree
    msg = derive.ajouter_mesure(t, a, alt)
    if msg:
        annoncer(msg)
        noter_journal(msg)
    if derive.calibree and not etait_calibree:
        noter_journal(f"calibration : u = {derive.u[0]:.5f} {derive.u[1]:.5f} "
                      f"{derive.u[2]:.5f}, b = {derive.b:.5f} m/s2")


def lire_port():
    """Appelee toutes les 10 ms : vide ce que la carte a envoye."""
    global port_serie, tampon
    if port_serie is None:
        connecter()
    else:
        try:
            n = port_serie.in_waiting
            if n > 0:
                donnees = port_serie.read(n).decode("utf-8", errors="ignore")
                if demarre:
                    tampon += donnees
                    lignes = tampon.split("\n")
                    tampon = lignes.pop()       # la derniere peut etre coupee
                    for ligne in lignes:
                        traiter_ligne(ligne)
        except (serial.SerialException, OSError):
            port_serie = None
            tampon = ""
            cartes.message = "Carte débranchée, en attente..."
            message_etat.config(text=cartes.message)
            noter_journal("carte debranchee")
    fenetre.after(10, lire_port)


# ---- mise en forme ----------------------------------------------------------
def fr(x, dec):
    """Nombre a la francaise : virgule, espace des milliers, signe explicite."""
    if round(x, dec) == 0:
        x = 0.0
        return f"{x:,.{dec}f}".replace(",", " ").replace(".", ",")
    return f"{x:+,.{dec}f}".replace(",", " ").replace(".", ",")


def altitude_texte(h):
    if abs(h) < 1.0:
        return fr(h * 100.0, 0) + " cm"
    if abs(h) < 100.0:
        return fr(h, 1) + " m"
    return fr(h, 0) + " m"


def chrono_texte(s):
    minutes, secondes = int(s // 60), int(s % 60)
    return f"{minutes} min {secondes:02d} s"


def annoncer(texte):
    global message_special, t_message_special
    message_special = texte
    t_message_special = time.monotonic()


def joli_pas(etendue, n=5):
    """Pas de graduation 1, 2 ou 5 x 10^k pour environ n graduations."""
    if etendue <= 0:
        return 1.0
    brut = etendue / n
    p = 10 ** math.floor(math.log10(brut))
    for m in (1, 2, 5, 10):
        if m * p >= brut:
            return m * p
    return 10 * p


def graduations(lo, hi, pas):
    debut = math.ceil(lo / pas - 1e-9) * pas
    valeurs = []
    x = debut
    while x <= hi + 1e-9 and len(valeurs) < 30:
        valeurs.append(0.0 if abs(x) < pas * 1e-9 else x)
        x += pas
    return valeurs


def etiquette(x, pas):
    dec = max(0, -int(math.floor(math.log10(pas)))) if pas < 1 else 0
    return f"{x:.{dec}f}".replace(".", ",")


# ---- affichage ----------------------------------------------------------------
def tracer():
    """Courbe h(t) de l'accelerometre et du barometre depuis la diapo 1."""
    toile.delete("all")
    if caches or not derive.calibree or len(derive.points) < 2:
        return
    larg, haut = toile.winfo_width(), toile.winfo_height()
    if larg < 100 or haut < 100:
        return
    lh = hauteur_ligne                  # hauteur d'une ligne de texte (px)
    mg, md = int(larg * 0.09), int(larg * 0.03)
    mh, mb = lh + 16, 2 * lh + 20

    pts = derive.points + [(derive.duree, derive.h, derive.baro_lisse())]
    t_max = max(60.0, pts[-1][0])
    valeurs = [p[1] for p in pts] + [p[2] for p in pts] + [0.0]
    y_lo, y_hi = min(valeurs), max(valeurs)
    if y_hi - y_lo < 1.0:                       # au moins 1 m de hauteur d'axe
        milieu = (y_hi + y_lo) / 2.0
        y_lo, y_hi = milieu - 0.5, milieu + 0.5
    marge = 0.08 * (y_hi - y_lo)
    y_lo, y_hi = y_lo - marge, y_hi + marge

    def px(t):
        return mg + (larg - mg - md) * t / t_max

    def py(y):
        return haut - mb - (haut - mh - mb) * (y - y_lo) / (y_hi - y_lo)

    # graduations : temps en minutes
    pas_x = joli_pas(t_max / 60.0)
    for m in graduations(0.0, t_max / 60.0, pas_x):
        x = px(m * 60.0)
        toile.create_line(x, haut - mb, x, mh, fill="#e6e6e6")
        toile.create_text(x, haut - mb + 6, text=etiquette(m, pas_x), anchor="n",
                          font=petit, fill="black")
    toile.create_text((mg + larg - md) / 2, haut - mb + lh + 12,
                      text="temps depuis la diapo 1 (min)", anchor="n", font=petit,
                      fill="black")
    pas_y = joli_pas(y_hi - y_lo, max(2, int((haut - mh - mb) / (1.4 * lh))))
    for y in graduations(y_lo, y_hi, pas_y):
        yy = py(y)
        toile.create_line(mg, yy, larg - md, yy, fill="#e6e6e6")
        toile.create_text(mg - 8, yy, text=etiquette(y, pas_y), anchor="e",
                          font=petit, fill="black")
    toile.create_text(mg, lh // 2 + 2, text="altitude (m)", anchor="w",
                      font=petit, fill="black")
    toile.create_line(mg, py(0.0), larg - md, py(0.0), fill="black", width=1)
    toile.create_rectangle(mg, mh, larg - md, haut - mb, outline="black", width=2)

    # barometre (gris) puis accelerometre (noir, epais) par-dessus
    for k, couleur, epaisseur in ((2, "#8c8c8c", 3), (1, "black", 5)):
        coords = []
        for p in pts:
            coords += [px(p[0]), py(p[k])]
        toile.create_line(*coords, fill=couleur, width=epaisseur)

    # legende au-dessus du cadre, a droite : elle ne cache jamais la courbe
    y_leg = lh // 2 + 2
    x = larg - md
    for texte, couleur, epaisseur in (("baromètre, même carte", "#8c8c8c", 3),
                                      ("accéléromètre seul", "black", 5)):
        id_texte = toile.create_text(x, y_leg, text=texte, anchor="e", font=petit,
                                     fill="black")
        x_gauche = toile.bbox(id_texte)[0]
        toile.create_line(x_gauche - 60, y_leg, x_gauche - 10, y_leg, fill=couleur,
                          width=epaisseur)
        x = x_gauche - 90


def afficher():
    """Appelee toutes les 200 ms : met a jour l'ecran."""
    global t_dernier_flush
    if demarre and not fige:
        if not derive.calibree:
            titre.config(text="Calibration : ne pas toucher la carte")
            gros.config(text="...")
            baro.config(text="")
            chrono.config(text="")
            biais.config(text="")
        elif caches:
            titre.config(text="Mesure en cours, carte immobile")
            gros.config(text="?")
            baro.config(text="")
            chrono.config(text=f"carte immobile depuis {chrono_texte(derive.duree)}")
            biais.config(text="")
        else:
            titre.config(text="Altitude de la carte, calculée avec l'accéléromètre seul")
            gros.config(text=altitude_texte(derive.h))
            baro.config(text=f"baromètre de la même carte : "
                             f"{altitude_texte(derive.baro_lisse())}")
            chrono.config(text=f"carte immobile depuis {chrono_texte(derive.duree)}")
            b = derive.biais_equivalent()
            if b is None:
                biais.config(text="")
            else:
                biais.config(text=f"erreur de biais équivalente : {fr(b * 1000.0, 2)} "
                                  f"mm/s²   (h = b.t² / 2)")
        trous = f"     trous : {derive.nb_trous}" if derive.nb_trous else ""
        bilan.config(text=f"{derive.nb_mesures} mesures{trous}     (V : révéler / cacher, "
                          f"Espace : figer, R R : recommencer)")
    if message_special and time.monotonic() - t_message_special < 6.0:
        message_etat.config(text=message_special)
    elif port_serie is None:
        message_etat.config(text=cartes.message)
    else:
        message_etat.config(text="")
    if journal is not None and time.monotonic() - t_dernier_flush > 1.0:
        t_dernier_flush = time.monotonic()
        try:
            journal.flush()
        except OSError:
            pass
    fenetre.after(200, afficher)


def rafraichir_courbe():
    if demarre and not fige:
        tracer()
    fenetre.after(1000, rafraichir_courbe)


# ---- touches -----------------------------------------------------------------
def touche_v(_evenement=None):
    global caches
    if demarre:
        caches = not caches
        if not fige:
            tracer()


def touche_espace(_evenement=None):
    global fige
    if not demarre:
        return
    fige = not fige
    if fige:
        titre.config(text="AFFICHAGE FIGÉ, la mesure continue   (Espace : reprendre)")


def touche_r(_evenement=None):
    global t_premier_r, tampon, fige, attente_recal
    if not demarre:
        return
    maintenant = time.monotonic()
    if maintenant - t_premier_r <= DOUBLE_R_S:
        t_premier_r = 0.0
        fige = False
        derive.recommencer()
        tampon = ""
        noter_journal("nouveau depart demande (R R)")
        if port_serie is not None and cartes.envoyer(port_serie, "r"):
            attente_recal = maintenant + cartes.ATTENTE_RECAL_S
            annoncer(cartes.MESSAGE_RECAL_EN_COURS)
        else:
            annoncer("Nouveau départ : calibration, ne pas toucher la carte")
        tracer()
    else:
        t_premier_r = maintenant
        annoncer("Appuie encore sur R dans les 2 s pour tout recommencer")


def demarrer(avec_caches):
    """Ecran de depart : on choisit si les resultats sont caches."""
    global caches, demarre, tampon
    if demarre:
        return
    caches = avec_caches
    demarre = True
    tampon = ""
    if port_serie is not None:
        try:
            port_serie.reset_input_buffer()     # rien d'avant le choix
        except (serial.SerialException, OSError):
            pass
    ouvrir_journal()
    choix.pack_forget()
    ecran.pack(fill="both", expand=True)


def basculer_plein_ecran(_evenement=None):
    fenetre.attributes("-fullscreen", not fenetre.attributes("-fullscreen"))


# ---- interface ---------------------------------------------------------------
fenetre = tk.Tk()
fenetre.title("LUNATIK - dérive de l'accéléromètre")
fenetre.configure(bg="white")
fenetre.geometry(f"{fenetre.winfo_screenwidth()}x{fenetre.winfo_screenheight()}+0+0")
fenetre.attributes("-fullscreen", True)
fenetre.bind("<F11>", basculer_plein_ecran)
fenetre.bind("<Escape>", lambda e: fenetre.destroy())
fenetre.bind("<space>", touche_espace)
fenetre.bind("<v>", touche_v)
fenetre.bind("<V>", touche_v)
fenetre.bind("<r>", touche_r)
fenetre.bind("<R>", touche_r)
fenetre.bind("<Key-1>", lambda e: demarrer(False))
fenetre.bind("<Key-2>", lambda e: demarrer(True))

h_ecran = fenetre.winfo_screenheight()
petit = ("Helvetica", h_ecran // 45)
moyen = ("Helvetica", h_ecran // 28)
enorme = ("Helvetica", h_ecran // 9, "bold")
hauteur_ligne = tkfont.Font(family="Helvetica", size=h_ecran // 45).metrics("linespace")

# ecran de depart
choix = tk.Frame(fenetre, bg="white")
choix.pack(fill="both", expand=True)
tk.Label(choix, text="Dérive de l'accéléromètre (carte B)", font=moyen,
         bg="white", fg="black").pack(pady=(h_ecran // 6, 40))
for texte, valeur in (("1 : résultats visibles en direct", False),
                      ("2 : résultats cachés jusqu'à la révélation (touche V)", True)):
    tk.Button(choix, text=texte, font=moyen, bg="white", fg="black", relief="solid",
              bd=2, padx=30, pady=15,
              command=lambda v=valeur: demarrer(v)).pack(pady=15)
tk.Label(choix, text="Posez la carte avant de choisir, puis ne la touchez plus",
         font=petit, bg="white", fg="#666666").pack(pady=40)

# ecran de mesure
ecran = tk.Frame(fenetre, bg="white")
titre = tk.Label(ecran, text="", font=moyen, bg="white", fg="black")
titre.pack(pady=(25, 0))
gros = tk.Label(ecran, text="", font=enorme, bg="white", fg="black")
gros.pack()
baro = tk.Label(ecran, text="", font=moyen, bg="white", fg="#555555")
baro.pack()
chrono = tk.Label(ecran, text="", font=petit, bg="white", fg="black")
chrono.pack(pady=(5, 0))
toile = tk.Canvas(ecran, bg="white", highlightthickness=0)
toile.pack(fill="both", expand=True, padx=20)
biais = tk.Label(ecran, text="", font=petit, bg="white", fg="black")
biais.pack()
bilan = tk.Label(ecran, text="", font=petit, bg="white", fg="#666666")
bilan.pack(pady=(0, 5))
message_etat = tk.Label(fenetre, text="Recherche de la carte...", font=petit,
                        bg="white", fg="#666666")
message_etat.pack(side="bottom", pady=(0, 10))

fenetre.after(10, lire_port)
fenetre.after(200, afficher)
fenetre.after(1000, rafraichir_courbe)
fenetre.mainloop()

if port_serie is not None:
    port_serie.close()
if journal is not None:
    try:
        journal.close()
    except OSError:
        pass
