import math
import sys
import time
import tkinter as tk
from matplotlib.figure import Figure
from matplotlib import rcParams
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

import serial

import cartes

PORT = cartes.trouver_port("A")
carte = serial.Serial(PORT)
ligne = carte.readline().decode("utf-8").split(",")
accel = math.sqrt((float(ligne[2])**2) + (float(ligne[3])**2) + (float(ligne[4])**2))
t_0 = float(ligne[0])
v = 0
h = 0
i = 0
t_liste = []
accel_liste = []
vitesse = [v]
alt = [h]

fenetre = tk.Tk()
fenetre.attributes("-fullscreen", True)
fenetre.configure(bg = "white")

figure = Figure(figsize=(10, 5))
graphique = figure.add_subplot()
courbe, = graphique.plot(t_liste, accel_liste, "k-", linewidth=4)

graphique.axhline(0, color='black', linewidth=1)
graphique.set_xlabel("Temps en secondes")
graphique.set_ylabel("Altitude en mètres")

toile = FigureCanvasTkAgg(figure, master=fenetre)
toile.get_tk_widget().pack(fill="both", expand=True)

courbe.set_data(t_liste, accel_liste)

graphique.relim()
graphique.autoscale_view()
toile.draw_idle()
rcParams["font.size"] = 18


def f():
    fenetre.destroy()
fenetre.bind("<Escape>", lambda e: fenetre.destroy())

label = tk.Label(fenetre, text="hello")
label.pack()

def afficher():
    global accel, v, h, i
    ligne = carte.readline().decode("utf-8").split(",")
    accel = math.sqrt((float(ligne[2])**2) + (float(ligne[3])**2) + (float(ligne[4])**2))
    accel_liste.append(accel)

    t = float(ligne[0]) - t_0
    t_liste.append(t)

    v += accel*t
    vitesse.append(v)
    h += v*t
    alt.append(h)

    accel = str(accel)
    label.config(text=accel)
    label.pack()

    courbe.set_data(t_liste, alt)
    graphique.relim()
    graphique.autoscale_view()
    toile.draw_idle()
    fenetre.after(10, afficher)


fenetre.after(10, afficher)



fenetre.mainloop()