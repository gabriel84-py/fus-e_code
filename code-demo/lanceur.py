# lanceur.py - LUNATIK : toutes les experiences de l'oral, dans l'ordre, en un clic
#
# Une seule fenetre de commande. Chaque bouton ouvre une demo en plein ecran,
# dans l'ordre de la presentation. Plusieurs demos peuvent tourner en meme
# temps : c'est le lanceur qui ouvre chaque carte UNE seule fois et qui
# partage ses lignes entre toutes les demos de cette carte.
#
#   Carte A : chute libre, angle, bruit du barometre, fausses apogees, demo 3
#   Carte B : derive de l'accelerometre (fil rouge)
#
# Utilisation :
#   - un bouton par experience, dans l'ordre de l'oral : un clic l'ouvre en
#     plein ecran (ou la remet devant si elle tourne deja) ;
#   - Echap sur l'ecran d'une experience : on l'ARRETE et on revient ici ;
#     sauf la derive (carte B) et les fausses apogees : Echap revient ici
#     mais la mesure CONTINUE derriere (un Echap de travers ne doit pas
#     effacer 15 min de derive). Elles s'arretent en quittant le lanceur ;
#   - F, de n'importe quel ecran : fausses apogees (compteurs caches) ;
#   - 1 a 9 dans le lanceur : le bouton correspondant ;
#   - toutes les touches habituelles des experiences marchent (R, V, A,
#     Espace, Z, X, F11).
#
# Video du vol (bouton 1) : ouverte dans QuickTime, en plein ecran, lecture
# automatique. La premiere fois, macOS demande d'autoriser le Terminal a
# piloter QuickTime : repondre OK (a faire AVANT le jour J). Echap quitte le
# plein ecran de QuickTime, Cmd+W ferme la video.
#
# Securites :
#   - une erreur imprevue dans une demo est notee dans le journal et la demo
#     continue (ses boucles de lecture et d'affichage sont relancees) ;
#   - le recalage R d'une demo n'efface pas les compteurs des autres demos
#     de la meme carte (seule la demo qui l'a demande recoit "#RECAL") ;
#   - carte debranchee : les demos l'annoncent et reprennent seules au
#     rebranchement ;
#   - quitter le lanceur demande une confirmation (deux clics, Cmd+Q aussi).
#
# Journal : dossier "journaux", fichier lanceur_AAAAMMJJ_HHMMSS.log.
#
# Installation : pip install pyserial
# Lancement    : python lanceur.py       (ou double-clic sur LANCEUR.command)
# Fichiers a cote de celui-ci : cartes.py, kalman.py, apogee.py et les demos.
#
# Pour les essais sans vraie carte (developpement seulement) : les variables
# d'environnement LUNATIK_PORT_A et LUNATIK_PORT_B imposent un port.

import builtins
import importlib.util
import os
import subprocess
import sys
import threading
import time
import tkinter as tk
import traceback

import serial

ICI = os.path.dirname(os.path.abspath(__file__))
if ICI not in sys.path:
    sys.path.insert(0, ICI)

import cartes as cartes_base            # numeros de serie et recherche des ports

# les demos lisent sys.argv (port impose, journal de vol) : le lanceur ne
# leur passe jamais d'argument
sys.argv = [sys.argv[0]]

BAUDS = 115200
DOSSIER_JOURNAUX = os.path.join(ICI, "journaux")
MAX_TAMPON_DEMO = 1_000_000      # octets en attente pour une demo qui ne lit plus
MAX_LIGNE = 4096                 # une "ligne" plus longue est du bruit
DELAI_REPONSE_RECAL_S = 10.0     # "#RECAL" attribue a la demo qui a envoye "r"
CONFIRMATION_S = 3.0             # delai pour le deuxieme clic de confirmation
DESSIN_ARRIERE_MS = 500          # une demo cachee se redessine 2 fois par seconde

# fonctions des demos qui tournent en boucle (elles se reprogrammment) :
# si l'une d'elles plante, le lanceur la relance quand meme
BOUCLES = ("lire_port", "dessiner", "afficher", "rafraichir", "rafraichir_courbe")

VIDEO = os.path.normpath(os.path.join(ICI, "..", "LUNATIK_telemetrie_sobre_4K.mp4"))


# ======================================================================
# Journal
# ======================================================================
class Journal:
    """Fichier texte des evenements et des erreurs (thread-safe)."""

    def __init__(self):
        self.verrou = threading.Lock()
        self.fichier = None
        try:
            os.makedirs(DOSSIER_JOURNAUX, exist_ok=True)
            nom = time.strftime("lanceur_%Y%m%d_%H%M%S.log")
            self.fichier = open(os.path.join(DOSSIER_JOURNAUX, nom), "a", encoding="utf-8")
        except OSError:
            self.fichier = None          # pas de journal : tout le reste marche

    def ecrire(self, texte):
        ligne = time.strftime("%H:%M:%S ") + texte
        try:
            print(ligne, flush=True)
        except Exception:
            pass
        with self.verrou:
            if self.fichier is None:
                return
            try:
                self.fichier.write(ligne + "\n")
                self.fichier.flush()
            except (OSError, ValueError):
                self.fichier = None

    def fermer(self):
        with self.verrou:
            if self.fichier is not None:
                try:
                    self.fichier.close()
                except OSError:
                    pass
                self.fichier = None


journal = Journal()


# ======================================================================
# Partage des cartes
# ======================================================================
class PortPartage:
    """Ce que recoit une demo a la place d'un vrai port serie.

    Memes fonctions que serial.Serial pour ce que les demos utilisent :
    in_waiting, read, write, reset_input_buffer, close. Les lignes de la
    carte y sont deposees par le thread de lecture du lanceur. Carte perdue :
    in_waiting / read / write levent serial.SerialException, exactement
    comme un vrai port debranche.
    """

    def __init__(self, carte, nom_demo):
        self.carte = carte
        self.nom_demo = nom_demo
        self.verrou = threading.Lock()
        self.donnees = bytearray()
        self.cassure = None          # texte de l'erreur une fois la carte perdue
        self.is_open = True

    # ---- cote demo -------------------------------------------------------
    def _verifier(self):
        if self.cassure is not None:
            raise serial.SerialException(self.cassure)
        if not self.is_open:
            raise serial.SerialException("port ferme")

    @property
    def in_waiting(self):
        with self.verrou:
            self._verifier()
            return len(self.donnees)

    def read(self, n=1):
        with self.verrou:
            self._verifier()
            n = max(0, min(int(n), len(self.donnees)))
            morceau = bytes(self.donnees[:n])
            del self.donnees[:n]
            return morceau

    def readline(self):
        with self.verrou:
            self._verifier()
            fin = self.donnees.find(b"\n")
            if fin < 0:
                return b""
            morceau = bytes(self.donnees[:fin + 1])
            del self.donnees[:fin + 1]
            return morceau

    def write(self, data):
        self._verifier()
        return self.carte.ecrire(self, bytes(data))

    def reset_input_buffer(self):
        with self.verrou:
            self.donnees.clear()     # ne leve jamais : vider est toujours possible

    def flush(self):
        pass

    def close(self):
        if self.is_open:
            self.is_open = False
            self.carte.desabonner(self)

    # ---- cote thread de lecture -------------------------------------------
    def deposer(self, ligne):
        with self.verrou:
            if not self.is_open or self.cassure is not None:
                return
            self.donnees += ligne
            if len(self.donnees) > MAX_TAMPON_DEMO:
                # demo qui ne lit plus : on ne garde que la fin, a partir
                # d'un debut de ligne
                del self.donnees[:len(self.donnees) - MAX_TAMPON_DEMO // 2]
                debut = self.donnees.find(b"\n")
                del self.donnees[:debut + 1]

    def casser(self, texte):
        with self.verrou:
            self.cassure = texte
            self.donnees.clear()


class CarteLanceur:
    """Une carte (A ou B) : un thread la cherche, l'ouvre, lit ses lignes et
    les distribue a toutes les demos abonnees."""

    def __init__(self, lettre, serie, port_impose):
        self.lettre = lettre
        self.serie = serie
        self.port_impose = port_impose
        self.verrou = threading.Lock()          # liste des abonnes
        self.verrou_ecriture = threading.Lock()
        self.abonnes = []
        self.port = None
        self.nom_port = None
        self.texte = f"Recherche de la carte {lettre}..."
        self.dernier_texte_note = ""
        self.tampon = bytearray()
        self.t_derniere_ligne = None
        self.nb_lignes = 0
        self.t_comptage = time.monotonic()
        self.cadence = 0.0
        self.demandeur_recal = None
        self.t_demande_recal = 0.0
        self.arret = threading.Event()
        self.thread = threading.Thread(target=self.boucle, name="carte " + lettre,
                                       daemon=True)

    # ---- thread ------------------------------------------------------------
    def demarrer(self):
        self.thread.start()

    def arreter(self):
        self.arret.set()
        self.thread.join(timeout=1.5)
        self.perdre("Lanceur fermé")

    def boucle(self):
        while not self.arret.is_set():
            try:
                if self.port is None:
                    self.chercher()
                    if self.port is None:
                        self.arret.wait(0.5)
                else:
                    self.lire()
            except Exception as e:      # jamais de thread mort
                journal.ecrire(f"carte {self.lettre} : erreur {e!r}\n"
                               + traceback.format_exc())
                self.perdre(f"Carte {self.lettre} : erreur de lecture, nouvelle tentative...")
                self.arret.wait(0.5)

    def noter(self, texte):
        self.texte = texte
        if texte != self.dernier_texte_note:
            self.dernier_texte_note = texte
            journal.ecrire(f"carte {self.lettre} : {texte}")

    def chercher(self):
        nom = self.port_impose
        if not nom:
            for p in cartes_base.lister():
                if self.serie and p.serial_number == self.serie:
                    nom = p.device
                    break
        if not nom:
            self.noter(f"Carte {self.lettre} non trouvée : branche son câble USB")
            return
        try:
            try:
                port = serial.Serial(nom, BAUDS, timeout=0.05, exclusive=True)
            except ValueError:
                port = serial.Serial(nom, BAUDS, timeout=0.05)    # systeme sans "exclusive"
        except (serial.SerialException, OSError, ValueError) as e:
            self.noter(f"Carte {self.lettre} : port {nom} impossible à ouvrir "
                       f"(une démo lancée hors du lanceur l'utilise ?)")
            journal.ecrire(f"carte {self.lettre} : {e!r}")
            return
        try:
            port.reset_input_buffer()
        except (serial.SerialException, OSError):
            pass
        self.tampon = bytearray()
        self.t_derniere_ligne = None
        self.nb_lignes = 0
        self.t_comptage = time.monotonic()
        self.cadence = 0.0
        self.nom_port = nom
        self.port = port
        self.noter(f"Carte {self.lettre} connectée sur {nom}")

    def lire(self):
        port = self.port
        try:
            n = port.in_waiting
            donnees = port.read(n if n > 0 else 1)     # attend au plus 50 ms
        except (serial.SerialException, OSError, TypeError, AttributeError) as e:
            journal.ecrire(f"carte {self.lettre} : perdue ({e!r})")
            self.perdre(f"Carte {self.lettre} débranchée, en attente...")
            return
        maintenant = time.monotonic()
        if maintenant - self.t_comptage >= 1.0:
            self.cadence = self.nb_lignes / (maintenant - self.t_comptage)
            self.nb_lignes = 0
            self.t_comptage = maintenant
        if not donnees:
            return
        self.tampon += donnees
        while True:
            fin = self.tampon.find(b"\n")
            if fin < 0:
                break
            ligne = bytes(self.tampon[:fin + 1])
            del self.tampon[:fin + 1]
            self.distribuer(ligne)
            self.nb_lignes += 1
            self.t_derniere_ligne = maintenant
        if len(self.tampon) > MAX_LIGNE:
            self.tampon = bytearray()       # pas de fin de ligne : bruit

    def distribuer(self, ligne):
        with self.verrou:
            abonnes = list(self.abonnes)
        if ligne.startswith(b"#RECAL"):
            demandeur = self.demandeur_recal
            recent = time.monotonic() - self.t_demande_recal < DELAI_REPONSE_RECAL_S
            self.demandeur_recal = None
            journal.ecrire(f"carte {self.lettre} : {ligne.decode('ascii', 'replace').strip()}")
            if demandeur in abonnes and recent:
                autre = (cartes_base.LIGNE_RECAL_AILLEURS + "\n").encode("ascii")
                for p in abonnes:
                    p.deposer(ligne if p is demandeur else autre)
                return
        for p in abonnes:
            p.deposer(ligne)

    def perdre(self, texte):
        """Carte perdue : port ferme, toutes les demos previennent."""
        port, self.port = self.port, None
        if port is not None:
            try:
                port.close()
            except Exception:
                pass
        with self.verrou:
            abonnes, self.abonnes = self.abonnes, []
        for p in abonnes:
            p.casser(texte)
        self.cadence = 0.0
        self.noter(texte)

    # ---- cote demos (thread de l'interface) ----------------------------------
    def trouver(self):
        if self.port is not None:
            return cartes_base.PREFIXE_PARTAGE + self.lettre, ""
        return None, self.texte

    def abonner(self, nom_demo):
        if self.port is None:
            return None, self.texte
        p = PortPartage(self, nom_demo)
        with self.verrou:
            self.abonnes.append(p)
        return p, f"Carte {self.lettre} connectée (partagée par le lanceur)"

    def desabonner(self, p):
        with self.verrou:
            if p in self.abonnes:
                self.abonnes.remove(p)
        if self.demandeur_recal is p:
            self.demandeur_recal = None

    def ecrire(self, p, data):
        port = self.port
        if port is None:
            raise serial.SerialException(f"carte {self.lettre} absente")
        if data.strip().lower() == b"r":
            self.demandeur_recal = p
            self.t_demande_recal = time.monotonic()
            journal.ecrire(f"carte {self.lettre} : recalage demandé par {p.nom_demo}")
        try:
            with self.verrou_ecriture:
                return port.write(data)
        except Exception as e:
            raise serial.SerialException(str(e))

    def etat(self):
        """(texte court, True si tout va bien) pour le bandeau du lanceur."""
        if self.port is None:
            return self.texte, False
        if self.t_derniere_ligne is None or time.monotonic() - self.t_derniere_ligne > 2.0:
            return (f"Carte {self.lettre} branchée mais muette (calibration en cours ? "
                    f"sinon débrancher / rebrancher)"), False
        return f"Carte {self.lettre} : {self.cadence:.0f} mesures/s", True


class AccesCarte:
    """Ce que voit le cartes.py d'UNE demo (cartes._partage)."""

    def __init__(self, lanceur, demo):
        self.lanceur = lanceur
        self.demo = demo

    def trouver(self, carte):
        c = self.lanceur.cartes.get(str(carte).upper())
        if c is None:
            return None, f"Carte {carte} inconnue"
        return c.trouver()

    def abonner(self, lettre):
        c = self.lanceur.cartes.get(lettre)
        if c is None:
            return None, f"Carte {lettre} inconnue"
        port, texte = c.abonner(self.demo.spec.nom)
        if port is not None:
            self.demo.ports.append(port)
        return port, texte


# ======================================================================
# Fenetre d'une demo
# ======================================================================
def cle_fonction(f):
    """Identifie une fonction ou une methode liee, de facon stable."""
    return (id(getattr(f, "__self__", None)), getattr(f, "__func__", f))


class FenetreDemo(tk.Toplevel):
    """Remplace tk.Tk() dans une demo : une fenetre du lanceur.

    - mainloop() ne fait rien (c'est le lanceur qui tourne) ;
    - after() protege chaque appel : une erreur est notee et une boucle
      plantee est relancee ;
    - destroy() annule tout ce qui etait programme et ferme les ports.
    """

    def __init__(self, demo):
        super().__init__(demo.lanceur.racine)
        self.demo = demo
        self.programmes = {}
        self.detruite = False
        self.en_cours = None
        self.replanifiee = False
        self.periodiques = set()
        self.configure(bg="white")
        # la demo qui a le clavier est celle qu'on regarde : elle seule se
        # redessine a pleine vitesse
        self.bind("<FocusIn>", lambda e: self.demo.lanceur.noter_devant(self.demo), add="+")

    def mainloop(self, n=0):
        return

    def after(self, ms, func=None, *args):
        if func is None:
            return tk.Toplevel.after(self, ms)
        cle = cle_fonction(func)
        nom = getattr(func, "__name__", "")
        if self.en_cours == cle:
            self.replanifiee = True
            self.periodiques.add(cle)
        delai = ms
        if nom == "dessiner" and not self.demo.devant():
            delai = max(ms, DESSIN_ARRIERE_MS)
        ident = None

        def appel():
            self.programmes.pop(ident, None)
            if self.detruite:
                return
            precedent = (self.en_cours, self.replanifiee)
            self.en_cours, self.replanifiee = cle, False
            try:
                func(*args)
            except KeyboardInterrupt:
                raise
            except BaseException:            # meme un sys.exit() ne ferme rien
                self.demo.erreur(traceback.format_exc())
                boucle = cle in self.periodiques or nom in BOUCLES
                if boucle and not self.replanifiee and not self.detruite:
                    self.after(max(ms, 10), func, *args)     # la boucle continue
            finally:
                self.en_cours, self.replanifiee = precedent

        ident = tk.Toplevel.after(self, delai, appel)
        self.programmes[ident] = True
        return ident

    def after_cancel(self, ident):
        self.programmes.pop(ident, None)
        try:
            tk.Toplevel.after_cancel(self, ident)
        except (tk.TclError, ValueError):
            pass

    def destroy(self):
        if self.detruite:
            return
        self.detruite = True
        for ident in list(self.programmes):
            try:
                tk.Toplevel.after_cancel(self, ident)
            except (tk.TclError, ValueError):
                pass
        self.programmes.clear()
        try:
            tk.Toplevel.destroy(self)
        except tk.TclError:
            pass


# ======================================================================
# Demos et etapes de l'oral
# ======================================================================
class SpecDemo:
    def __init__(self, nom, fichier, carte, titre, au_lancement=None, proteger=False):
        self.nom = nom
        self.fichier = fichier
        self.carte = carte
        self.titre = titre
        self.au_lancement = au_lancement      # fonction(ns) appelee apres l'ouverture
        self.proteger = proteger              # mesure longue : ne pas la perdre


def reveler(ns):
    """V seulement si c'est cache : appuyer deux fois ne recache pas."""
    if ns.get("caches"):
        ns["touche_v"]()


def cacher(ns):
    if not ns.get("caches"):
        ns["touche_v"]()


def double_r(ns):
    ns["t_premier_r"] = 0.0
    ns["touche_r"]()
    ns["touche_r"]()


SPECS = {
    "derive": SpecDemo("derive", "derive-biais.py", "B", "dérive de l'accéléromètre",
                       au_lancement=lambda ns: ns["demarrer"](True), proteger=True),
    "chute": SpecDemo("chute", "chute-libre.py", "A", "chute libre"),
    "angle": SpecDemo("angle", "angle-cale.py", "A", "angle sur la cale"),
    "bruit": SpecDemo("bruit", "bruit-baro.py", "A", "bruit du baromètre"),
    "fausses": SpecDemo("fausses", "fuasse-apogee.py", "A", "fausses apogées",
                        au_lancement=lambda ns: ns["demarrer"](True), proteger=True),
    "apogee": SpecDemo("apogee", "detect-apo.py", "A", "détection d'apogée"),
    "general": SpecDemo("general", "general.py", "A", "boîte à outils"),
}

# (texte du bouton, demo, mode)
#   mode "lancer"  : ouvre la demo, ou la remet devant si elle tourne deja
#   mode "reveler" : montre la derive deja lancee et revele son resultat
#   mode "video"   : video du vol dans QuickTime
ETAPES = [
    ("Vidéo du vol", "video", "video"),
    ("Dérive de l'accéléromètre (fil rouge, carte B)", "derive", "lancer"),
    ("Que mesure l'accéléromètre ?", "chute", "lancer"),
    ("Angle sur la cale", "angle", "lancer"),
    ("Révéler la dérive", "derive", "reveler"),
    ("Ne respirez plus : bruit du baromètre", "bruit", "lancer"),
    ("Fausses apogées : N décroissances   (touche F)", "fausses", "lancer"),
    ("Détection d'apogée", "apogee", "lancer"),
    ("Boîte à outils (questions du jury)", "general", "lancer"),
]


class DemoEnCours:
    """Une demo ouverte : sa fenetre, son espace de noms, ses ports."""

    def __init__(self, lanceur, spec):
        self.lanceur = lanceur
        self.spec = spec
        self.ns = None
        self.fenetre = None
        self.ports = []
        self.nb_erreurs = 0
        self.derniere_erreur = ""
        self.erreurs_notees = {}

    def devant(self):
        return self.lanceur.devant is self

    def erreur(self, trace):
        self.nb_erreurs += 1
        derniere = trace.strip().splitlines()[-1] if trace.strip() else "erreur"
        self.derniere_erreur = derniere[:90]
        # une meme erreur qui se repete n'est ecrite en entier que 3 fois
        n = self.erreurs_notees.get(derniere, 0) + 1
        self.erreurs_notees[derniere] = n
        if n <= 3:
            journal.ecrire(f"ERREUR dans {self.spec.fichier} :\n{trace}")
        elif n in (10, 100, 1000) or n % 10000 == 0:
            journal.ecrire(f"ERREUR dans {self.spec.fichier} (x{n}) : {derniere}")

    def charger_module(self, nom):
        """Copie privee de cartes.py / kalman.py / apogee.py pour cette demo."""
        chemin = os.path.join(ICI, nom + ".py")
        if not os.path.exists(chemin):
            return None
        spec = importlib.util.spec_from_file_location(nom, chemin)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        return module

    def ouvrir(self):
        """Execute le fichier de la demo dans le lanceur. Leve en cas d'echec."""
        chemin = os.path.join(ICI, self.spec.fichier)
        with open(chemin, encoding="utf-8") as f:
            source = f.read()
        code = compile(source, chemin, "exec")

        prives = {}
        for nom in ("cartes", "kalman", "apogee"):
            module = self.charger_module(nom)
            if module is not None:
                prives[nom] = module
        if "cartes" not in prives:
            raise RuntimeError("cartes.py introuvable à côté du lanceur")
        prives["cartes"]._partage = AccesCarte(self.lanceur, self)

        def importer(nom, globals=None, locals=None, fromlist=(), level=0):
            if level == 0 and nom in prives:
                return prives[nom]
            return builtins.__import__(nom, globals, locals, fromlist, level)

        integres = dict(builtins.__dict__)
        integres["__import__"] = importer
        self.ns = {"__name__": "__main__", "__file__": chemin,
                   "__builtins__": integres}

        fenetres = []

        def fabrique(*_args, **_kwargs):
            if fenetres:
                raise RuntimeError("une démo ne doit ouvrir qu'une fenêtre")
            f = FenetreDemo(self)
            fenetres.append(f)
            return f

        ancien_tk = tk.Tk
        tk.Tk = fabrique
        try:
            exec(code, self.ns)
        except BaseException:
            for f in fenetres:
                f.destroy()
            self.fermer_ports()
            raise
        finally:
            tk.Tk = ancien_tk

        if not fenetres:
            raise RuntimeError("la démo n'a pas ouvert de fenêtre")
        self.fenetre = fenetres[0]
        # Echap (ou la case de fermeture) : arrete la demo et revient au
        # lanceur ; derive et fausses apogees continuent derriere
        self.fenetre.bind("<Escape>", lambda e: self.lanceur.echap(self))
        self.fenetre.protocol("WM_DELETE_WINDOW", lambda: self.lanceur.echap(self))
        if self.spec.au_lancement is not None:
            self.spec.au_lancement(self.ns)

    def vivante(self):
        if self.fenetre is None or self.fenetre.detruite:
            return False
        try:
            return bool(self.fenetre.winfo_exists())
        except tk.TclError:
            return False

    def fermer_ports(self):
        for p in self.ports:
            try:
                p.close()
            except Exception:
                pass
        self.ports = []

    def fermer(self):
        if self.fenetre is not None:
            self.fenetre.destroy()
        self.fermer_ports()
        # le journal CSV de la derive est ferme proprement
        j = self.ns.get("journal") if self.ns else None
        if j is not None:
            try:
                j.close()
            except Exception:
                pass


# ======================================================================
# Fenetre du lanceur
# ======================================================================
class Lanceur:
    def __init__(self):
        self.racine = tk.Tk()
        r = self.racine
        r.title("LUNATIK - lanceur des expériences")
        r.configure(bg="white")
        r.report_callback_exception = self.erreur_interface

        self.cartes = {}
        for lettre, serie in (("A", cartes_base.SERIE_CARTE_A),
                              ("B", cartes_base.SERIE_CARTE_B)):
            impose = os.environ.get("LUNATIK_PORT_" + lettre, "").strip() or None
            self.cartes[lettre] = CarteLanceur(lettre, serie, impose)

        self.demos = {}              # nom -> DemoEnCours
        self.devant = None           # DemoEnCours au premier plan, None = lanceur
        self.confirmations = {}      # cle -> heure du premier clic
        self.message = ""
        self.t_message = 0.0
        self.quitte = False

        larg, haut = r.winfo_screenwidth(), r.winfo_screenheight()
        r.geometry(f"{larg}x{haut}+0+0")
        # tailles en PIXELS (nombres negatifs) : meme rendu quel que soit
        # l'ecran ; tout tient dans 85 % de la hauteur (barre de menu du Mac)
        u = max(10, haut // 60)
        self.f_titre = ("Helvetica", -int(u * 2.2), "bold")
        self.f_texte = ("Helvetica", -u)
        self.f_petit = ("Helvetica", -max(10, int(u * 0.85)))
        self.f_bouton = ("Helvetica", -int(u * 1.45), "bold")
        self.espace = max(3, haut // 150)           # entre deux boutons
        self.espace_bouton = max(4, haut // 110)    # hauteur dans un bouton

        self.construire()

        r.protocol("WM_DELETE_WINDOW", self.demander_quitter)
        try:
            r.createcommand("::tk::mac::Quit", self.demander_quitter)    # Cmd+Q
        except tk.TclError:
            pass
        r.bind("<FocusIn>", lambda e: self.noter_devant(None), add="+")
        r.bind_all("<KeyPress-f>", self.touche_f)
        r.bind_all("<KeyPress-F>", self.touche_f)
        for k in range(len(ETAPES)):
            r.bind(f"<KeyPress-{k + 1}>", lambda e, k=k: self.bouton_principal(k))

        journal.ecrire("lanceur démarré, dossier " + ICI)
        for c in self.cartes.values():
            c.demarrer()
        r.after(300, self.rafraichir)

    # ---- construction ------------------------------------------------------
    def construire(self):
        r = self.racine
        tk.Label(r, text="LUNATIK", font=self.f_titre, bg="white",
                 fg="black").pack(pady=(25, 10))
        colonne = tk.Frame(r, bg="white")
        colonne.pack(expand=True)
        self.boutons = []
        for k, (texte, nom, mode) in enumerate(ETAPES):
            b = self.creer_bouton(colonne, texte, lambda k=k: self.bouton_principal(k))
            b.pack(fill="x", pady=self.espace)
            self.boutons.append(b)
        self.l_message = tk.Label(r, text="", font=self.f_texte, bg="white", fg="black")
        self.l_message.pack(pady=(10, 0))
        self.l_cartes = tk.Label(r, text="", font=self.f_petit, bg="white", fg="#555555")
        self.l_cartes.pack(pady=(4, 0))
        tk.Label(r, text="Échap : arrêter l'expérience et revenir ici        "
                         "F : fausses apogées",
                 font=self.f_petit, bg="white", fg="#555555").pack(pady=(2, 16))

    def creer_bouton(self, parent, texte, commande):
        """Bouton en Label : meme rendu noir et blanc sur Mac et Windows."""
        b = tk.Label(parent, text=texte, font=self.f_bouton, cursor="hand2",
                     bg="white", fg="black", relief="solid", bd=3,
                     padx=40, pady=self.espace_bouton)
        b.texte = texte
        b.bind("<Button-1>", lambda e: commande())
        return b

    # ---- messages ----------------------------------------------------------------
    def annoncer(self, texte):
        self.message = texte
        self.t_message = time.monotonic()
        self.l_message.config(text=texte)
        journal.ecrire("lanceur : " + texte)

    def erreur_interface(self, exc, valeur, tb):
        trace = "".join(traceback.format_exception(exc, valeur, tb))
        journal.ecrire("ERREUR (interface) :\n" + trace)
        try:
            self.annoncer("Erreur imprévue (notée dans le journal) : "
                          + str(valeur)[:80] + " - tout continue")
        except Exception:
            pass

    # ---- demos ---------------------------------------------------------------
    def demo(self, nom):
        d = self.demos.get(nom)
        if d is not None and not d.vivante():
            d.fermer_ports()
            del self.demos[nom]
            d = None
        return d

    def lancer(self, nom):
        """Ouvre la demo, ou la remet devant si elle tourne deja."""
        d = self.demo(nom)
        if d is not None:
            self.montrer(d)
            return d
        spec = SPECS[nom]
        d = DemoEnCours(self, spec)
        journal.ecrire(f"ouverture de {spec.fichier}")
        try:
            d.ouvrir()
        except KeyboardInterrupt:
            raise
        except BaseException:
            trace = traceback.format_exc()
            journal.ecrire(f"ECHEC de l'ouverture de {spec.fichier} :\n{trace}")
            d.fermer()
            self.annoncer(f"Impossible d'ouvrir {spec.fichier} : "
                          f"{trace.strip().splitlines()[-1][:90]}")
            return None
        self.demos[nom] = d
        self.montrer(d)
        return d

    def montrer(self, d):
        f = d.fenetre
        self.devant = d
        try:
            f.deiconify()
            f.lift()
            f.focus_force()
        except tk.TclError:
            pass

    def noter_devant(self, d):
        if not self.quitte:
            self.devant = d

    def montrer_lanceur(self):
        self.devant = None
        try:
            self.racine.deiconify()
            self.racine.lift()
            self.racine.focus_force()
        except tk.TclError:
            pass

    def bouton_principal(self, k):
        texte, nom, mode = ETAPES[k]
        if mode == "video":
            self.lancer_video()
            return
        if mode == "reveler":
            d = self.demo(nom)
            if d is None:
                self.annoncer("La dérive n'a pas été lancée (bouton 2) : rien à révéler")
                return
            self.montrer(d)
            self.appliquer(d, reveler)
            return
        self.lancer(nom)

    def echap(self, demo):
        """Echap sur une demo : on l'arrete (sauf mesure longue) et on revient."""
        for nom, d in list(self.demos.items()):
            if d is not demo:
                continue
            if d.spec.proteger:
                self.montrer_lanceur()
                self.annoncer(f"{d.spec.titre} : la mesure continue derrière")
                return
            journal.ecrire(f"arrêt de {d.spec.fichier} (Échap)")
            del self.demos[nom]
            if self.devant is d:
                self.devant = None
            d.fermer()
            break
        else:
            if demo.vivante():
                demo.fermer()
        self.montrer_lanceur()

    def action(self, nom, fonction, texte=""):
        """Applique une action a une demo ouverte (utilise par les essais)."""
        d = self.demo(nom)
        if d is None:
            self.annoncer(f"La démo \"{SPECS[nom].titre}\" n'est pas lancée")
            return
        self.montrer(d)
        self.appliquer(d, fonction)

    def appliquer(self, d, fonction):
        try:
            fonction(d.ns)
        except Exception:
            trace = traceback.format_exc()
            d.erreur(trace)
            self.annoncer("Action impossible : " + trace.strip().splitlines()[-1][:90])

    # ---- video du vol -----------------------------------------------------------
    def lancer_video(self):
        if not os.path.exists(VIDEO):
            self.annoncer("Vidéo introuvable : " + VIDEO)
            return
        self.devant = None
        journal.ecrire("lancement de la vidéo " + VIDEO)
        try:
            if sys.platform == "darwin":
                chemin = VIDEO.replace("\\", "\\\\").replace('"', '\\"')
                script = ('tell application "QuickTime Player"\n'
                          '  activate\n'
                          f'  set doc to open (POSIX file "{chemin}")\n'
                          '  delay 0.5\n'
                          '  tell doc to present\n'
                          '  tell doc to play\n'
                          'end tell')
                proc = subprocess.Popen(["osascript", "-e", script],
                                        stdout=subprocess.PIPE, stderr=subprocess.PIPE)
                self.racine.after(500, lambda: self.verifier_video(proc, 0))
            elif sys.platform.startswith("win"):
                os.startfile(VIDEO)
            else:
                subprocess.Popen(["xdg-open", VIDEO])
            self.annoncer("Vidéo lancée")
        except Exception as e:
            journal.ecrire("vidéo : " + repr(e))
            self.ouvrir_video_simplement()

    def verifier_video(self, proc, n):
        """Si QuickTime refuse d'etre pilote, on ouvre au moins la video."""
        code = proc.poll()
        if code is None:
            if n < 40:                  # 20 s au plus
                self.racine.after(500, lambda: self.verifier_video(proc, n + 1))
            return
        if code != 0:
            try:
                erreur = proc.stderr.read().decode("utf-8", "replace").strip()
            except Exception:
                erreur = ""
            journal.ecrire(f"vidéo : osascript a échoué ({code}) {erreur}")
            self.ouvrir_video_simplement()
            self.annoncer("QuickTime n'a pas accepté la lecture automatique : vidéo "
                          "ouverte, appuyer sur Espace pour la lire (autoriser le "
                          "Terminal dans Réglages > Confidentialité > Automatisation)")

    def ouvrir_video_simplement(self):
        try:
            if sys.platform == "darwin":
                subprocess.Popen(["open", VIDEO])
            elif sys.platform.startswith("win"):
                os.startfile(VIDEO)
            else:
                subprocess.Popen(["xdg-open", VIDEO])
        except Exception as e:
            journal.ecrire("vidéo : " + repr(e))
            self.annoncer("Impossible d'ouvrir la vidéo : " + str(e)[:80])

    def touche_f(self, evenement):
        if isinstance(evenement.widget, (tk.Entry, tk.Text, tk.Spinbox)):
            return                  # on tape du texte (champ de l'angle)
        self.lancer("fausses")

    # ---- confirmations en deux clics ----------------------------------------------
    def confirme(self, cle):
        maintenant = time.monotonic()
        if maintenant - self.confirmations.get(cle, -1e9) <= CONFIRMATION_S:
            self.confirmations.pop(cle, None)
            return True
        self.confirmations[cle] = maintenant
        return False

    def demander_quitter(self):
        ouvertes = [d for d in list(self.demos.values()) if d.vivante()]
        if ouvertes and not self.confirme("quitter"):
            self.montrer_lanceur()
            self.annoncer(f"{len(ouvertes)} démo(s) ouverte(s) : cliquer encore sur "
                          f"Quitter (ou Cmd+Q) dans les 3 s pour tout fermer")
            return
        self.quitter()

    def quitter(self):
        if self.quitte:
            return
        self.quitte = True
        journal.ecrire("fermeture du lanceur")
        for d in list(self.demos.values()):
            try:
                d.fermer()
            except Exception:
                pass
        self.demos.clear()
        for c in self.cartes.values():
            try:
                c.arreter()
            except Exception:
                pass
        journal.fermer()
        try:
            self.racine.destroy()
        except tk.TclError:
            pass

    # ---- mise a jour de l'ecran du lanceur -------------------------------------------
    def rafraichir(self):
        if self.quitte:
            return
        try:
            self.rafraichir_cartes()
            self.rafraichir_lignes()
            if self.message and time.monotonic() - self.t_message > 8.0:
                self.message = ""
                self.l_message.config(text="")
        finally:
            self.racine.after(300, self.rafraichir)

    def rafraichir_cartes(self):
        textes = []
        tout_va_bien = True
        for lettre, c in self.cartes.items():
            texte, ok = c.etat()
            textes.append(texte)
            tout_va_bien = tout_va_bien and ok
        texte = "        ".join(textes)
        if self.l_cartes.cget("text") != texte:
            self.l_cartes.config(text=texte)
        couleur = "#555555" if tout_va_bien else "#b00000"
        if self.l_cartes.cget("fg") != couleur:
            self.l_cartes.config(fg=couleur)

    def rafraichir_lignes(self):
        for k, (texte, nom, mode) in enumerate(ETAPES):
            b = self.boutons[k]
            en_cours = mode == "lancer" and self.demo(nom) is not None
            voulu = texte + ("   -   en cours" if en_cours else "")
            if mode == "video" and not os.path.exists(VIDEO):
                voulu = texte + "   -   introuvable"
            if b.cget("text") != voulu:
                b.config(text=voulu)
            fond, encre = ("black", "white") if en_cours else ("white", "black")
            if b.cget("bg") != fond:
                b.config(bg=fond, fg=encre)

    def lancer_boucle(self):
        try:
            self.racine.mainloop()
        finally:
            if not self.quitte:
                self.quitter()


if __name__ == "__main__":
    Lanceur().lancer_boucle()
