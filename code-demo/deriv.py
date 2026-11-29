import math
import sys
import time
import tkinter as tk
from matplotlib.figure import Figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

import serial

import cartes

PORT = cartes.trouver_port("A")
carte = serial.Serial(PORT)
ligne = carte.readline().decode("utf-8").split(",")
accel = math.sqrt((float(ligne[2])**2) + (float(ligne[3])**2) + (float(ligne[4])**2))
t = float(ligne[0])
t_liste = []
accel_liste = []

fenetre = tk.Tk()
fenetre.attributes("-fullscreen", True)
fenetre.configure(bg = "white")

figure = Figure(figsize=(10, 5))
graphique = figure.add_subplot()
courbe, = graphique.plot(t_liste, accel_liste, "k-", linewidth=4)

def f():
    fenetre.destroy()
fenetre.bind("<Escape>", f)

label = tk.Label(fenetre, text="hello")
label.pack()

def afficher():
    global accel
    ligne = carte.readline().decode("utf-8").split(",")
    accel = math.sqrt((float(ligne[2])**2) + (float(ligne[3])**2) + (float(ligne[4])**2))
    accel_liste.append(accel)
    t = float(ligne[0])
    t_liste.append(t)
    accel = str(accel)
    label.config(text=accel)
    label.pack()
    fenetre.after(10, afficher)

fenetre.after(10, afficher)



fenetre.mainloop()