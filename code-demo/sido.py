import tkinter as tk
import serial
import cartes
from matplotlib import figure
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

PORT = cartes.trouver_port(cartes.SERIE_CARTE_A)
ser = serial.Serial(PORT, 115200, timeout=0.05)

racine = tk.Tk()
racine.title("LUNATIK - dérive de l'accéléromètre")
racine.config(bg="white")
racine.attributes("-fullscreen", True)
h = []
t = []
ligne = ser.readline().decode("utf-8").strip()
ligne = ligne.split(",")
t0 = float(ligne[0])
accelong = float(ligne[4])
t.append(0)
h.append(accelong)

cadre = tk.Frame(racine, bg="white")
cadre.pack(fill="both", expand=True)
fig = figure.Figure(figsize=(10, 6)) 
a = fig.add_subplot()
courbe, = a.plot(t, h, "k-", linewidth=2)
courbe.set_data(t, h)
a.relim()
a.autoscale_view()
a.set_xlabel("temps (s)")
a.set_ylabel("altitude (m)")
figu = FigureCanvasTkAgg(fig,master=cadre)
figu.draw()
figu.get_tk_widget().pack(fill=tk.BOTH, expand=True)
i = 0

texte1 = tk.Label(
    cadre,
    text="En attente...",
    font=("Helvetica", 60)
)
texte1.pack()

def lire_port():
    global i
    if ser.in_waiting:
        ligne = ser.readline().decode("utf-8").strip()
        ligne = ligne.split(",")
        accelong = float(ligne[4])
        tmtn = float(ligne[0])
        texte1.config(text=accelong)
        t.append(t0-tmtn)
        i += 1
        h.append(accelong*0.5*(t[i]**2))
        courbe.set_data(t, h)
        a.relim()
        a.autoscale_view()
        figu.draw()

    # On programme la prochaine lecture
    racine.after(10, lire_port)

racine.bind("<Escape>", lambda e: racine.destroy())

racine.after(10, lire_port)

racine.mainloop()