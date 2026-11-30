import pylab as py # import d'une bibliothèque pour dessiner

import matplotlib.pyplot as plt


"------ Mesures pour le satellite Spirale A ------ "
# t en min
t=[0,5,10,15,20,25,30]

# Latitude (degrés)
lat = [0.7744, 0.8550, 0.9299, 1.0021, 1.0716, 1.1382, 1.2028]

# Longitude (degrés)
lon = [86.7796, 87.8813, 88.9132, 89.8831, 90.8075, 91.6919, 92.5489]

# Vitesse (km/s)
v = [3.22, 3.13, 3.05, 2.98, 2.91, 2.86, 2.82]

# Altitude (km)
h = [15076, 15129, 15732, 15999, 16229, 16419, 15473]

T = [7600521.6, 19414080, 31558464, 59355072,
    374336640, 929577600, 2651184000, 5206982400]

a = [57909000000, 108210000000, 149560000000,
     227940000000, 778340000000, 1426700000000,
     2870700000000, 4498400000000]

T2 = []
a3 = []

for i in T:
    T2.append(i**2)

for i in a:
    a3.append(i**3)

pi=py.pi
G = 6.67e-11
k = T2[1]/a3[1]
print(k)
m = (4*pi**2) / (k * G)
print(m)

plt.plot(T2, a3)
plt.xlabel("a (x)")
plt.ylabel("T (y)")
plt.title("")
plt.grid(True)
plt.show()



"------------ Constantes ------------ "
Rt=6378.0 # Rayon de la Trre en km
Js=1436.066 # Jour sideral en min
w=360/Js # Vitesse angulaire de la Terre en degrés/min
 # valeur de π

# nombre de positions à traiter
n=len(t)

" ------------ Initialisation des listes ------------ "
r=[]
lonGeo=[]
S=[]
N=[]

""" -----------------------------
positions du satellite
dans le référentiel géocentrique
------------------------------"""
for i in range(n):
	r.append(h[i]+Rt) # distance entre le centre de la Terre et le satellite
	lonGeo.append((lon[i]+w*t[i])*pi/180) # longiture en radians dans le référentiel géocentrique

for i in range(0,n-1):
    rMoy=(r[i]+r[i+1])/2
    S.append(((rMoy*rMoy)*(lonGeo[i+1]-lonGeo[i]))/2)
    N.append(i+1)

" ------------ tracer le graphe ------------ "
py.grid() # afficher la grille
py.ylim(0,1.1*max(S)) # échelle axe des ordonnées
py.xlabel("Numéro de l'intervalle") # étiquette axe des abscisses
py.ylabel("Aire balayée en 5 min (km²)") # étiquette axe des ordonnées

py.plot(N,S,marker="o",linewidth =1) # placer et relier les points

py.show() # Montrer le graphe