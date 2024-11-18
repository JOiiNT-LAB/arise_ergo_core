import numpy as np

def project_vector_on_plane(n_plane, v):
    """
    Proietta il vettore v sul piano definito dalla normale n_plane.
    :param n_plane: Vettore normale al piano (numpy array)
    :param v: Vettore da proiettare (numpy array)
    :return: Vettore proiettato sul piano
    """
    n_plane = np.array(n_plane)
    v = np.array(v)
    return v - np.dot(v, n_plane) / np.dot(n_plane, n_plane) * n_plane

def angle(v, u):
    """
    Calcola l'angolo in gradi tra due vettori v e u.
    :param v: Primo vettore (numpy array)
    :param u: Secondo vettore (numpy array)
    :return: Angolo in gradi tra v e u
    """
    v = np.array(v)
    u = np.array(u)
    return np.arccos(np.dot(v, u) / (np.linalg.norm(v) * np.linalg.norm(u))) * 180 / np.pi
