import math
import sys
import time
import tkinter as tk
from matplotlib.figure import Figure
from matplotlib import rcParams
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

import serial

import cartes

PORT = cartes.trouver_port("B")
carte = serial.Serial(PORT)
ligne = carte.readline().decode("utf-8").split(",")
accel = math.sqrt((float(ligne[2])**2) + (float(ligne[3])**2) + (float(ligne[4])**2))
a = accel - 9.81
t_0 = float(ligne[0])
dt = 0
v = 0
h = 0
i = 0
t_liste = [0]
print(t_liste, "init")
vitesse = [v]
alt = [h]
print(alt, "init")

fenetre = tk.Tk()
fenetre.attributes("-fullscreen", True)
fenetre.configure(bg = "white")

figure = Figure(figsize=(10, 5))
graphique = figure.add_subplot()
courbe, = graphique.plot(t_liste, alt, "k-", linewidth=4)

graphique.axhline(0, color='red', linewidth=1)
graphique.set_xlabel("Temps en secondes")
graphique.set_ylabel("Altitude en mètres")

toile = FigureCanvasTkAgg(figure, master=fenetre)
toile.get_tk_widget().pack(fill="both", expand=True)
ligne = carte.readline().decode("utf-8").split(",")
accel_base = math.sqrt((float(ligne[2])**2) + (float(ligne[3])**2) + (float(ligne[4])**2))


courbe.set_data(t_liste, alt)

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
    a = accel - accel_base

    t = float(ligne[0]) - t_0
    t_liste.append(t)
    dt = t-t_liste[i]
    print(dt)
    v += a*dt
    vitesse.append(v)
    h += (vitesse[i]+v)*dt/2
    alt.append(h)

    accel = str(accel)
    label.config(text=a)
    label.pack()

    courbe.set_data(t_liste, alt)
    graphique.relim()
    graphique.autoscale_view()
    toile.draw_idle()
    i += 1
    fenetre.after(10, afficher)


fenetre.after(10, afficher)



fenetre.mainloop()