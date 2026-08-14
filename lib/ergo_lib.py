import numpy as np

def project_vector_on_plane(v, n_plane):
    """
    Projects vector v onto the plane defined by normal n_plane.
    :param n_plane: Normal vector to the plane (numpy array)
    :param v: Vector to project (numpy array)
    :return: Vector projected onto the plane
    """
    n_plane = np.array(n_plane)
    v = np.array(v)
    return v - np.dot(v, n_plane) / np.dot(n_plane, n_plane) * n_plane

# def angle(v, u):
#     """
#     Computes the angle in degrees between two vectors v and u.
#     :param v: First vector (numpy array)
#     :param u: Second vector (numpy array)
#     :return: Angle in degrees between v and u
#     """
#     v = np.array(v)
#     u = np.array(u)
#     return np.arccos(np.dot(v, u) / (np.linalg.norm(v) * np.linalg.norm(u))) * 180 / np.pi


def angle(v, u):
    # Convert the vectors to numpy arrays, if they aren't already
    v = np.array(v, dtype=float)
    u = np.array(u, dtype=float)

    # Compute the norms
    norm_v = np.linalg.norm(v)
    norm_u = np.linalg.norm(u)

    # Handle zero-norm vectors
    if norm_v == 0 or norm_u == 0:
        raise ValueError("One of the vectors has zero norm, cannot compute the angle.")

    # Compute the dot product and normalize
    dot_product = np.dot(v, u)
    cos_theta = dot_product / (norm_v * norm_u)

    # Clip to ensure arccos's domain
    cos_theta = np.clip(cos_theta, -1, 1)

    # Compute the angle in degrees
    angle = np.arccos(cos_theta) * 180 / np.pi
    return angle
