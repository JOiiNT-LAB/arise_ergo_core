import numpy as np

def project_vector_on_plane(v, n_plane):
    """
    Proietta il vettore v sul piano definito dalla normale n_plane.
    :param n_plane: Vettore normale al piano (numpy array)
    :param v: Vettore da proiettare (numpy array)
    :return: Vettore proiettato sul piano
    """
    n_plane = np.array(n_plane)
    v = np.array(v)
    return v - np.dot(v, n_plane) / np.dot(n_plane, n_plane) * n_plane

# def angle(v, u):
#     """
#     Calcola l'angolo in gradi tra due vettori v e u.
#     :param v: Primo vettore (numpy array)
#     :param u: Secondo vettore (numpy array)
#     :return: Angolo in gradi tra v e u
#     """
#     v = np.array(v)
#     u = np.array(u)
#     return np.arccos(np.dot(v, u) / (np.linalg.norm(v) * np.linalg.norm(u))) * 180 / np.pi


def angle(v, u):
    # Converti i vettori in array numpy, se non lo sono già
    v = np.array(v, dtype=float)
    u = np.array(u, dtype=float)
    
    # Calcola le norme
    norm_v = np.linalg.norm(v)
    norm_u = np.linalg.norm(u)
    
    # Gestisci vettori nulli
    if norm_v == 0 or norm_u == 0:
        raise ValueError("Uno dei vettori ha norma nulla, impossibile calcolare l'angolo.")
    
    # Calcola il prodotto scalare e normalizza
    dot_product = np.dot(v, u)
    cos_theta = dot_product / (norm_v * norm_u)
    
    # Clipping per garantire il dominio di arccos
    cos_theta = np.clip(cos_theta, -1, 1)
    
    # Calcola l'angolo in gradi
    angle = np.arccos(cos_theta) * 180 / np.pi
    return angle
