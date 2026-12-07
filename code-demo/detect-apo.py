# detect-apo.py - LUNATIK, demo 3 de l'oral : la vraie detection d'apogee
#
# La carte (code.py = demo_usb.py) est reliee au PC. On l'arme avec la touche
# A, on la monte d'environ 1,5 m le long d'une regle, puis on redescend.
# L'ecran trace en direct :
#   - l'altitude brute du barometre (points gris)
#   - l'altitude du filtre de Kalman (trait noir)
#   - le maximum retenu et le seuil 51 cm en dessous (pointilles)
# La detection est faite par apogee.py, le MEME fichier que dans la fusee :
# seuil de 0,51 m sous le maximum, confirme sur 2 mesures.
#
# ---- Pourquoi le Kalman tourne sur le PC (SOURCE_KALMAN = "pc") ----------
# Le Kalman de la carte integre l'axe long de l'accelerometre, comme en vol.
# En vol la fusee reste presque verticale ; a la main, non : des que la carte
# s'incline, une partie de la gravite passe sur les autres axes, le filtre
# croit que la carte accelere et l'altitude part en dents de scie ou
# s'envole ("Kalman qui s'emballe"). Le biais n'est aussi juste que dans
# l'orientation ou il a ete mesure.
# Ici, le PC fait tourner kalman.py, le MEME fichier que la fusee, mais on lui
# donne la NORME de l'acceleration (racine de ax2 + ay2 + az2) : elle vaut g
# au repos quelle que soit l'orientation, donc tenir la carte un peu penchee
# ne cree plus d'acceleration fantome.
# SOURCE_KALMAN = "carte" revient a l'ancien fonctionnement (Kalman de la
# carte, recalage par la commande "r").
#
# ---- Ce qui a ete blinde -------------------------------------------------
#   - plus de desarmement : si la carte bouge pendant la calibration, on
#     attend simplement qu'elle soit immobile (15 s maximum) ;
#   - comme en PRE_LAUNCH, tant que la carte est immobile avant la montee,
#     le biais, l'altitude et la vitesse sont recales en continu ;
#   - redemarrage de la carte ou cable debranche : detecte, on repart propre ;
#   - trou dans les mesures : le Kalman est remis a zero au lieu de diverger ;
#   - Kalman qui s'ecarte du barometre pendant l'essai : essai annule avec
#     un message, plutot qu'un faux resultat ;
#   - echelle verticale automatique : plus de courbes collees en haut ou en
#     bas de l'ecran ;
#   - legende sortie du graphique : le texte du temps de detection ne peut
#     plus passer dessus, et les textes du resultat restent dans l'ecran ;
#   - pause : seul l'affichage se fige, les mesures continuent derriere.
#
# Fichiers a mettre a cote de ce programme : apogee.py et kalman.py (les
# copies exactes de src/ de la fusee) et cartes.py.
#
# Installation : pip install pyserial
# Lancement    : python detect-apo.py              (port trouve tout seul)
#                python detect-apo.py COM5         (Windows, port impose)
# Touches      : A = armer (ou nouvel essai)
#                R = RECALAGE de la carte sans la debrancher (biais, zero du
#                    barometre, Kalman de la carte), puis tout repart de zero
#                Espace = PAUSE de l'affichage ; Espace encore = reprise
#                F11 = plein ecran oui/non, Echap = quitter

import math
import time
import tkinter as tk
import tkinter.font as tkfont
from collections import deque

import serial

import cartes                           # choix de la carte A ou B, port exclusif

from apogee import ApogeeDetection     # le detecteur qui vole dans la fusee

try:
    import kalman as kalman_fusee       # le filtre qui vole dans la fusee
except ImportError:
    kalman_fusee = None

CARTE = "A"              # carte des demos (numeros de serie dans cartes.py)
SOURCE_KALMAN = "pc"     # "pc" (conseille) ou "carte"

FENETRE_S = 10.0         # duree affichee a l'ecran (s)
ECHELLE_MIN = (-1.0, 2.5)    # echelle verticale minimale autour du zero (m)
ECHELLE_MAX = (-5.0, 10.0)   # au-dela, les points sont colles au bord
APRES_S = 2.5            # on montre encore 2,5 s apres la detection, puis on fige
MONTEE_MIN = 0.5         # m : montee a franchir avant que la detection commence

# Kalman sur le PC
PERIODE_BARO_S = 0.22        # correction barometrique, comme en vol
FENETRE_IMMOBILE_S = 0.4     # duree de mesure du repos (comme N_RECAL)
MESURES_IMMOBILE_MIN = 8     # au moins 8 mesures dans cette fenetre
SEUIL_IMMOBILE = 0.15        # m/s2 : ecart-type de la norme au repos
G_REPOS = (9.3, 10.3)        # m/s2 : norme plausible au repos ; une acceleration
                             # reguliere de la main n'est pas prise pour du repos
ATTENTE_IMMOBILE_MAX_S = 15.0
TROU_MAX_S = 0.5             # plus de 0,5 s sans mesure : Kalman remis a zero
DECROCHAGE_M = 2.0           # Kalman a plus de 2 m du barometre lisse : essai annule

# Kalman de la carte (SOURCE_KALMAN = "carte")
RELANCE_RECAL_S = 1.0        # carte qui a bouge : on redemande un recalage
DELAI_RECAL_S = 3.0          # sans aucune reponse (ancien code.py) : armee quand meme

# position des colonnes dans une trame (meme ordre que le journal SD)
COL_T, COL_A1, COL_A2, COL_A3 = 0, 2, 3, 4
COL_ALT_BARO, COL_Z_KALMAN = 10, 14
NB_COLONNES = 17

if SOURCE_KALMAN == "pc" and kalman_fusee is None:
    SOURCE_KALMAN = "carte"
    ALERTE_DEMARRAGE = "kalman.py introuvable a cote du programme : Kalman de la carte utilise"
else:
    ALERTE_DEMARRAGE = ""


def virgule(x, n):
    """Nombre avec n decimales et une virgule, a la francaise."""
    return f"{x:.{n}f}".replace(".", ",")


class Demo:
    """Toute la logique, sans affichage : mesures, Kalman, armement, detection.

    Etats : "desarmee" -> A -> "calibration" -> "armee" (attend la montee)
            -> "montee" (detection active) -> "apogee"
    """

    def __init__(self, source):
        self.source = source
        self.mesures = deque()       # (t_carte, altitude baro, altitude Kalman)
        self.detecteur = ApogeeDetection()
        self.etat = "desarmee"
        self.avertissement = ALERTE_DEMARRAGE
        self.reference = None        # altitude au moment de l'armement (le zero)
        self.t_sommet = self.h_sommet = None
        self.t_detection = self.h_detection = None
        self.t_derniere = None       # temps carte de la derniere trame
        self.t_debut_calibration = 0.0
        self.t_dernier_recal = 0.0
        self.a_envoyer = []          # commandes pour la carte ("r")
        self.attente_recal = 0.0     # heure (PC) jusqu'a laquelle on attend "#RECAL"
        # Kalman du PC
        self.kal = None              # None tant que la carte n'a pas ete immobile
        self.repos = deque()         # (t, norme, baro) des 0,4 dernieres secondes
        self.t_derniere_correction = None
        self.baro_lisse = None

    # ---- outils ---------------------------------------------------------
    def nouvel_essai(self):
        self.detecteur.reset()
        self.reference = None
        self.t_sommet = self.h_sommet = None
        self.t_detection = self.h_detection = None

    def desarmer(self, message):
        self.nouvel_essai()
        self.etat = "desarmee"
        self.avertissement = message

    def oublier_carte(self, message):
        """Carte redemarree ou rebranchee : on repart de zero."""
        self.mesures.clear()
        self.repos.clear()
        self.kal = None
        self.t_derniere = None
        self.t_derniere_correction = None
        self.baro_lisse = None
        self.desarmer(message)

    def immobile(self):
        """(biais, altitude baro moyenne, ecart-type) si la carte est au repos."""
        if len(self.repos) < MESURES_IMMOBILE_MIN:
            return None
        if self.repos[-1][0] - self.repos[0][0] < 0.75 * FENETRE_IMMOBILE_S:
            return None
        n = len(self.repos)
        moy = sum(r[1] for r in self.repos) / n
        ecart = math.sqrt(sum((r[1] - moy) ** 2 for r in self.repos) / (n - 1))
        if ecart > SEUIL_IMMOBILE:
            return None
        if not G_REPOS[0] <= moy <= G_REPOS[1]:
            return None                  # acceleration reguliere, pas du repos
        h0 = sum(r[2] for r in self.repos) / n
        return moy, h0, ecart

    def recaler(self, repos):
        """Meme logique que la commande "r" de la carte et que PRE_LAUNCH."""
        b, h0, ecart = repos
        if self.kal is None:
            self.kal = kalman_fusee.Kalman(0.01, None)
        k = self.kal
        n = len(self.repos)
        k.b = b
        k.h = h0
        k.v = 0.0
        k.p_hh = k.r / n
        k.p_hv = 0.0
        k.p_hb = 0.0
        k.p_vv = 0.0
        k.p_vb = 0.0
        k.p_bb = max(ecart, 1e-3) ** 2 / n
        self.baro_lisse = h0

    # ---- une ligne recue de la carte --------------------------------------
    def ligne(self, texte, maintenant):
        texte = texte.strip()
        if not texte:
            return
        if texte.startswith("#"):
            if texte.startswith("#RECAL") and self.attente_recal:
                # reponse a la touche R
                self.attente_recal = 0.0
                self.oublier_carte(cartes.reponse_recalage(texte))
            elif texte.startswith("#RECAL"):
                self.reponse_recalage(texte, maintenant)
            elif cartes.recalage_ailleurs(texte):
                # une autre demo a recale la carte : nouveau zero du
                # barometre, le filtre repart de la carte au repos
                self.oublier_carte("Carte recalée par une autre démo : A pour armer à nouveau")
            elif texte.startswith("#ERREUR"):
                self.avertissement = "Message de la carte : " + texte[1:60]
            return
        if self.attente_recal and maintenant < self.attente_recal:
            return                       # mesures d'avant le recalage : ignorees
        champs = texte.split(",")
        if len(champs) != NB_COLONNES:
            return
        try:
            t = float(champs[COL_T])
            a1 = float(champs[COL_A1])
            a2 = float(champs[COL_A2])
            a3 = float(champs[COL_A3])
            baro = float(champs[COL_ALT_BARO])
            kal_carte = float(champs[COL_Z_KALMAN])
        except ValueError:
            return                       # ligne d'en-tete ou ligne coupee
        if not all(math.isfinite(x) for x in (t, a1, a2, a3, baro)):
            return
        if not math.isfinite(kal_carte):
            if self.source == "carte":
                return                   # le Kalman de la carte est inutilisable
            kal_carte = 0.0              # colonne inutile avec le Kalman du PC
        self.mesure(t, math.sqrt(a1 * a1 + a2 * a2 + a3 * a3), baro, kal_carte)

    def mesure(self, t, norme, baro, kal_carte):
        # la carte a redemarre : son horloge est repartie de zero
        if self.t_derniere is not None and t < self.t_derniere - 0.5:
            self.oublier_carte("La carte a redémarré : A pour armer à nouveau")
        trou = self.t_derniere is not None and t - self.t_derniere > TROU_MAX_S
        if self.t_derniere is not None and t <= self.t_derniere and not trou:
            return                       # trame en double ou dans le desordre
        dt = 0.0 if self.t_derniere is None else t - self.t_derniere
        self.t_derniere = t

        if self.source == "pc":
            h = self.kalman_pc(t, dt, norme, baro, trou)
        else:
            h = kal_carte
        if h is None:
            # pas encore de Kalman : on trace seulement le barometre
            self.ajouter(t, baro, None)
            return
        self.ajouter(t, baro, h)
        self.machine_etat(t, h, baro)

    def ajouter(self, t, baro, h):
        self.mesures.append((t, baro, h))
        while self.mesures and self.mesures[0][0] < t - 2 * FENETRE_S:
            self.mesures.popleft()

    def kalman_pc(self, t, dt, norme, baro, trou):
        """Fait avancer kalman.py ; renvoie l'altitude filtree ou None."""
        self.repos.append((t, norme, baro))
        while self.repos and self.repos[0][0] < t - FENETRE_IMMOBILE_S:
            self.repos.popleft()

        if trou and self.kal is not None:
            self.kal = None
            if self.etat == "montee":
                self.desarmer("Mesures interrompues pendant l'essai : A pour recommencer")

        repos = self.immobile()
        avant_decollage = self.etat in ("desarmee", "calibration", "armee")
        if repos is not None and (self.kal is None or avant_decollage):
            # PRE_LAUNCH : tant que la carte est immobile, tout est recale
            self.recaler(repos)
            self.t_derniere_correction = t
            return self.kal.h
        if self.kal is None:
            return None

        self.kal.prediction(dt, norme)
        if t - self.t_derniere_correction >= PERIODE_BARO_S:
            self.kal.update(baro)
            self.t_derniere_correction = t
        # barometre lisse (environ 0,5 s) pour reperer un Kalman decroche
        self.baro_lisse += min(1.0, dt / 0.5) * (baro - self.baro_lisse)
        return self.kal.h

    def machine_etat(self, t, h, baro):
        if self.etat == "calibration" and self.source == "pc":
            if self.immobile() is not None:
                self.etat = "armee"
                self.avertissement = ""

        if self.etat == "armee":
            if self.reference is None:
                self.reference = h               # le zero : la carte au repos
            elif self.source == "pc" and self.immobile() is not None and h < self.reference:
                # carte reposee plus bas : le zero la suit. Jamais vers le
                # haut : une montee lente et reguliere ressemble a du repos
                # pour l'accelerometre, le zero ne doit pas monter avec elle
                self.reference = h
            elif h - self.reference >= MONTEE_MIN:
                self.etat = "montee"             # "decollage" : detection active
                self.detecteur.reset()

        if self.etat == "montee":
            if self.source == "pc" and abs(h - self.baro_lisse) > DECROCHAGE_M:
                self.desarmer("Kalman décroché du baromètre : essai annulé, A pour recommencer")
                return
            if self.detecteur.maxi is None or h >= self.detecteur.maxi:
                self.t_sommet, self.h_sommet = t, h      # nouveau maximum
            if self.detecteur.detection(h):
                self.etat = "apogee"
                self.t_detection, self.h_detection = t, h

    # ---- armement ---------------------------------------------------------
    def armer(self, maintenant):
        """Touche A : nouvel essai. Ne desarme jamais, au pire attend."""
        if not self.mesures:
            self.avertissement = "Aucune mesure de la carte : vérifie le câble"
            return
        self.nouvel_essai()
        self.avertissement = ""
        self.etat = "calibration"
        self.t_debut_calibration = maintenant
        if self.source == "carte":
            self.a_envoyer.append("r")
            self.t_dernier_recal = maintenant

    def reponse_recalage(self, texte, maintenant):
        if self.etat != "calibration" or self.source != "carte":
            return
        if " ok" in texte:
            self.etat = "armee"
            self.avertissement = ""
        else:
            # la carte a bouge : pas de desarmement, on redemande un peu plus tard
            self.avertissement = "La carte a bougé : tenez-la immobile..."
            self.t_dernier_recal = maintenant - RELANCE_RECAL_S + 0.3

    def recaler_carte(self, maintenant):
        """Touche R : la carte refait son recalage complet, on repart de zero."""
        self.a_envoyer.append("r")
        self.oublier_carte(cartes.MESSAGE_RECAL_EN_COURS)
        self.attente_recal = maintenant + cartes.ATTENTE_RECAL_S

    def surveiller(self, maintenant):
        """Appelee regulierement : delais de la calibration et du recalage."""
        if self.attente_recal and maintenant > self.attente_recal:
            self.attente_recal = 0.0
            self.desarmer("Pas de réponse de la carte au recalage (code.py à jour ?)")
        if self.etat != "calibration":
            return
        attente = maintenant - self.t_debut_calibration
        if self.source == "carte":
            if maintenant - self.t_dernier_recal > RELANCE_RECAL_S and \
                    self.avertissement.startswith("La carte a bougé"):
                self.a_envoyer.append("r")
                self.t_dernier_recal = maintenant
            elif attente > DELAI_RECAL_S and not self.avertissement:
                self.etat = "armee"
                self.avertissement = "Carte sans recalage (ancien code.py ?) : armée quand même"
        if self.etat == "calibration" and attente > ATTENTE_IMMOBILE_MAX_S:
            self.desarmer("Carte jamais immobile : posez-la contre la règle, puis A")


# ======================================================================
# Affichage
# ======================================================================
class Ecran:
    def __init__(self, demo):
        self.demo = demo
        self.port = None
        self.tampon = ""
        self.t_dernier_essai = 0.0
        self.pause = False
        self.etait_connecte = False

        f = self.fenetre = tk.Tk()
        f.title("LUNATIK - détection d'apogée")
        f.configure(bg="white")
        f.attributes("-fullscreen", True)
        f.bind("<F11>", lambda e: f.attributes("-fullscreen", not f.attributes("-fullscreen")))
        f.bind("<Escape>", lambda e: f.destroy())
        f.bind("<space>", self.basculer_pause)
        f.bind("<KeyPress-a>", self.armer)
        f.bind("<KeyPress-A>", self.armer)
        f.bind("<KeyPress-r>", self.recaler)
        f.bind("<KeyPress-R>", self.recaler)

        h = f.winfo_screenheight()
        self.petit = ("Helvetica", max(12, h // 45))
        self.moyen_gras = ("Helvetica", max(14, h // 30), "bold")
        self.grand = ("Helvetica", max(20, h // 16), "bold")

        larg = f.winfo_screenwidth() - 60      # textes longs : retour a la ligne
        self.statut = tk.Label(f, text="", font=self.grand, bg="white", fg="black",
                               wraplength=larg)
        self.statut.pack(pady=(15, 0))
        # legende HORS du graphique
        self.legende = tk.Canvas(f, bg="white", highlightthickness=0,
                                 height=max(30, h // 28))
        self.legende.pack(fill="x", padx=20)
        self.zone = tk.Canvas(f, bg="white", highlightthickness=0)
        self.zone.pack(fill="both", expand=True, padx=20)
        self.consigne = tk.Label(f, text="", font=self.moyen_gras, bg="white", fg="black",
                                 wraplength=larg)
        self.consigne.pack(pady=5)
        self.message_etat = tk.Label(f, text="Recherche de la carte...", font=self.petit,
                                     bg="white", fg="#666666")
        self.message_etat.pack(pady=(0, 10))

        self.legende.bind("<Configure>", lambda e: self.dessiner_legende())
        f.after(10, self.lire_port)
        f.after(40, self.dessiner)

    # ---- port serie -----------------------------------------------------
    def connecter(self):
        """Cherche la carte (au plus deux fois par seconde) et ouvre son port."""
        if time.monotonic() - self.t_dernier_essai < 0.5:
            return
        self.t_dernier_essai = time.monotonic()
        nom = cartes.trouver_port(CARTE)
        if nom is not None:
            self.port = cartes.ouvrir(nom)
            self.tampon = ""
            if self.port is not None and self.etait_connecte:
                # rebranchement : la carte a peut-etre redemarre
                self.demo.oublier_carte("Carte rebranchée : A pour armer à nouveau")
            if self.port is not None:
                self.etait_connecte = True
        self.message_etat.config(text=cartes.message)

    def lire_port(self):
        """Appelee toutes les 10 ms : vide ce que la carte a envoye."""
        maintenant = time.monotonic()
        try:
            if self.port is None:
                self.connecter()
            else:
                while self.demo.a_envoyer:
                    if not cartes.envoyer(self.port, self.demo.a_envoyer.pop(0)):
                        raise serial.SerialException("ecriture impossible")
                n = self.port.in_waiting
                if n > 0:
                    self.tampon += self.port.read(n).decode("utf-8", errors="ignore")
                    lignes = self.tampon.split("\n")
                    self.tampon = lignes.pop()[-500:]   # derniere ligne peut etre coupee
                    for ligne in lignes:
                        self.demo.ligne(ligne, maintenant)
            self.demo.surveiller(maintenant)
        except (serial.SerialException, OSError, ValueError):
            try:
                if self.port is not None:
                    self.port.close()
            except Exception:
                pass
            self.port = None
            cartes.message = "Carte débranchée, en attente..."
            self.message_etat.config(text=cartes.message)
        except Exception as e:
            # une erreur imprevue ne doit jamais figer la demo
            self.demo.avertissement = "Erreur : " + str(e)[:60]
        self.fenetre.after(10, self.lire_port)

    # ---- touches ----------------------------------------------------------
    def armer(self, _evenement=None):
        if self.pause:
            self.basculer_pause()        # A pendant la pause : reprise + armement
        if self.port is None:
            self.demo.avertissement = "Carte non connectée : vérifie le câble"
            return
        self.demo.armer(time.monotonic())

    def recaler(self, _evenement=None):
        if self.pause:
            self.basculer_pause()
        if self.port is None:
            self.demo.avertissement = "Carte non connectée : vérifie le câble"
            return
        self.demo.recaler_carte(time.monotonic())

    def basculer_pause(self, _evenement=None):
        self.pause = not self.pause

    # ---- dessin -----------------------------------------------------------
    def dessiner_legende(self):
        """Legende alignee a droite, au-dessus du graphique (jamais dedans)."""
        c = self.legende
        c.delete("all")
        lg = c.winfo_width()
        y = c.winfo_height() / 2
        nom = ("Kalman (kalman.py de la fusée)" if self.demo.source == "pc"
               else "Kalman de la carte")
        police = tkfont.Font(font=self.petit)
        w1 = police.measure("baromètre brut")
        w2 = police.measure(nom)
        x = max(10, lg - 40 - (22 + w1 + 50 + 52 + w2))
        c.create_oval(x, y - 6, x + 12, y + 6, fill="#9a9a9a", outline="")
        c.create_text(x + 22, y, text="baromètre brut", anchor="w", font=self.petit, fill="black")
        x2 = x + 22 + w1 + 50
        c.create_line(x2, y, x2 + 40, y, fill="black", width=5)
        c.create_text(x2 + 52, y, text=nom, anchor="w", font=self.petit, fill="black")

    def dessiner(self):
        try:
            self.textes()
            if not self.pause:
                self.dessiner_courbes()
        except Exception as e:
            self.demo.avertissement = "Erreur d'affichage : " + str(e)[:60]
        self.fenetre.after(40, self.dessiner)

    def dessiner_courbes(self):
        d = self.demo
        z = self.zone
        z.delete("all")
        largeur = z.winfo_width()
        hauteur = z.winfo_height()
        if largeur < 50 or hauteur < 50:
            return
        gauche, droite = int(largeur * 0.09), largeur - 40
        haut, bas = 45, hauteur - int(hauteur * 0.10)

        if d.mesures:
            fin = d.mesures[-1][0]
            if d.etat == "apogee":
                fin = min(fin, d.t_detection + APRES_S)    # la courbe se fige
        else:
            fin = FENETRE_S
        debut = fin - FENETRE_S
        visibles = [m for m in d.mesures if debut <= m[0] <= fin]

        # zero de l'echelle : le point d'armement, sinon la moyenne du barometre
        if d.reference is not None:
            zero = d.reference
        elif visibles:
            zero = sum(m[1] for m in visibles) / len(visibles)
        else:
            zero = 0.0

        # echelle verticale : au moins ECHELLE_MIN, elargie si besoin
        valeurs = [m[1] - zero for m in visibles] + \
                  [m[2] - zero for m in visibles if m[2] is not None]
        bas_m, haut_m = ECHELLE_MIN
        if valeurs:
            bas_m = min(bas_m, math.floor((min(valeurs) - 0.2) * 2) / 2)
            haut_m = max(haut_m, math.ceil((max(valeurs) + 0.2) * 2) / 2)
        bas_m = max(bas_m, ECHELLE_MAX[0])
        haut_m = min(haut_m, ECHELLE_MAX[1])
        pas = 0.5 if haut_m - bas_m <= 5 else 1.0 if haut_m - bas_m <= 10 else 2.0

        def x(t):
            return gauche + (t - debut) / FENETRE_S * (droite - gauche)

        def y(alt):
            e = max(bas_m, min(haut_m, alt - zero))
            return bas - (e - bas_m) / (haut_m - bas_m) * (bas - haut)

        # graduations verticales, comptees depuis le zero
        e = math.ceil(bas_m / pas) * pas
        while e <= haut_m + 1e-9:
            z.create_line(gauche, y(zero + e), droite, y(zero + e), fill="#dddddd")
            texte = ("+" if e > 0 else "") + virgule(e, 1)
            z.create_text(gauche - 12, y(zero + e), text=texte, anchor="e",
                          font=self.petit, fill="black")
            e += pas
        titre = "altitude depuis l'armement (m)" if d.reference is not None else "altitude (m)"
        z.create_text(gauche - 40, haut - 14, text=titre, anchor="sw",
                      font=self.petit, fill="black")

        # graduations horizontales : une par seconde, comptees depuis la fin
        for k in range(int(FENETRE_S) + 1):
            xx = x(fin - k)
            z.create_line(xx, bas, xx, bas + 10, fill="black", width=2)
            z.create_text(xx, bas + 14, text=f"-{k} s" if k else "0 s", anchor="n",
                          font=self.petit, fill="black")
        z.create_line(gauche, bas, droite, bas, fill="black", width=2)

        # avant la montee : la ligne a franchir pour que la detection commence
        if d.etat == "armee" and d.reference is not None:
            yy = y(d.reference + MONTEE_MIN)
            z.create_line(gauche, yy, droite, yy, fill="#888888", width=2, dash=(4, 6))
            z.create_text(gauche + 8, yy - 4, anchor="sw", font=self.petit, fill="#666666",
                          text=f"+{virgule(100 * MONTEE_MIN, 0)} cm : la détection commence")

        # maximum retenu et seuil 51 cm en dessous
        if d.etat in ("montee", "apogee") and d.h_sommet is not None:
            z.create_line(gauche, y(d.h_sommet), droite, y(d.h_sommet),
                          fill="black", width=2, dash=(10, 8))
            z.create_text(gauche + 8, y(d.h_sommet) - 4, text="maximum", anchor="sw",
                          font=self.petit, fill="black")
            seuil = d.h_sommet - d.detecteur.seuil
            z.create_line(gauche, y(seuil), droite, y(seuil), fill="#888888", width=2, dash=(4, 6))
            z.create_text(gauche + 8, y(seuil) - 4, text="maximum - 51 cm", anchor="sw",
                          font=self.petit, fill="#666666")

        # courbes : baro brut en points gris, Kalman en trait noir
        r = 4
        for t, baro, kal in visibles:
            z.create_oval(x(t) - r, y(baro) - r, x(t) + r, y(baro) + r,
                          fill="#9a9a9a", outline="")
        points = []
        for t, baro, kal in visibles:
            if kal is None:
                if len(points) >= 4:
                    z.create_line(*points, fill="black", width=5)
                points = []
            else:
                points += [x(t), y(kal)]
        if len(points) >= 4:
            z.create_line(*points, fill="black", width=5)

        # resultat de la detection : sommet, point de detection, ecarts
        if d.etat == "apogee":
            self.dessiner_resultat(x, y, gauche, droite, haut, bas)

    def dessiner_resultat(self, x, y, gauche, droite, haut, bas):
        d = self.demo
        z = self.zone
        r = 11
        xs, ys = x(d.t_sommet), y(d.h_sommet)
        xd, yd = x(d.t_detection), y(d.h_detection)
        z.create_oval(xs - r, ys - r, xs + r, ys + r, fill="black", outline="")
        z.create_oval(xd - r, yd - r, xd + r, yd + r, fill="white", outline="black", width=4)

        # ecart vertical (cm) : a droite du point de detection, ou a gauche s'il
        # n'y a pas la place
        texte_cm = f"{virgule(100 * (d.h_sommet - d.h_detection), 0)} cm"
        if xd + 230 < droite:
            xf, ancre, xt = xd + 40, "w", xd + 55
        else:
            xf, ancre, xt = xs - 40, "e", xs - 55
        self.fleche(xf, ys, xf, yd)
        z.create_text(xt, (ys + yd) / 2, anchor=ancre, font=self.moyen_gras,
                      text=texte_cm, fill="black")

        # ecart en temps (s) : au-dessus du sommet, ou en dessous du point de
        # detection si le sommet est trop pres du haut
        texte_s = f"{virgule(d.t_detection - d.t_sommet, 2)} s"
        if ys - 100 > haut:
            yf, yt, ancre_t = ys - 45, ys - 55, "s"
        else:
            yf, yt, ancre_t = min(bas - 40, yd + 45), min(bas - 30, yd + 55), "n"
        if abs(xd - xs) > 8:
            self.fleche(xs, yf, xd, yf)
        xm = min(max((xs + xd) / 2, gauche + 80), droite - 80)
        z.create_text(xm, yt, anchor=ancre_t, font=self.moyen_gras, text=texte_s, fill="black")

    def fleche(self, x1, y1, x2, y2):
        self.zone.create_line(x1, y1, x2, y2, fill="black", width=3, arrow="both",
                              arrowshape=(16, 20, 6))

    def textes(self):
        """Les lignes de texte au-dessus et au-dessous du graphique."""
        d = self.demo
        debut = "PAUSE - " if self.pause else ""
        if d.etat == "desarmee":
            self.statut.config(text=debut + "Carte désarmée")
            if d.source == "pc" and d.kal is None and d.mesures:
                defaut = "Posez la carte immobile un instant pour initialiser le filtre"
            else:
                defaut = "Carte immobile au pied de la règle, puis A : armer     (R : recalage)"
            self.consigne.config(text=d.avertissement or defaut)
        elif d.etat == "calibration":
            self.statut.config(text=debut + "Calibration : ne bougez plus")
            self.consigne.config(text=d.avertissement or
                                 "Mesure du biais de l'accéléromètre au repos...")
        elif d.etat in ("armee", "montee"):
            self.statut.config(text=debut + "Carte ARMÉE")
            self.consigne.config(text=d.avertissement or
                                 "Montez la carte le long de la règle, puis redescendez")
        else:
            self.statut.config(text=debut + "APOGÉE DÉTECTÉE")
            self.consigne.config(
                text=f"Détection {virgule(100 * (d.h_sommet - d.h_detection), 0)} cm sous le sommet, "
                     f"{virgule(d.t_detection - d.t_sommet, 2)} s après     "
                     f"(A : nouvel essai)")
        if self.port is None:
            self.message_etat.config(text=cartes.message)

    def lancer(self):
        self.fenetre.mainloop()
        if self.port is not None:
            try:
                self.port.close()
            except Exception:
                pass


if __name__ == "__main__":
    ecran = Ecran(Demo(SOURCE_KALMAN))     # nomme : le lanceur pilote ses touches
    ecran.lancer()
