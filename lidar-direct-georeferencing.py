from mpl_toolkits.mplot3d import Axes3D
import numpy as np
import matplotlib.pyplot as plt

# Déclaration des chemins des fichiers
GPS = r"C:\Users\Usuario\Downloads\COURS\TL\Mini_Projet 2\Donnees_Integrees-GPS&INS\export_dgps_event2.txt"
scan_files = [
    r"C:\Users\Usuario\Downloads\COURS\TL\Mini_Projet 2\Donnees_Scanner-Faro\LS579_051.xyz",
    r"C:\Users\Usuario\Downloads\COURS\TL\Mini_Projet 2\Donnees_Scanner-Faro\LS579_052.xyz",
    r"C:\Users\Usuario\Downloads\COURS\TL\Mini_Projet 2\Donnees_Scanner-Faro\LS579_053.xyz",
    r"C:\Users\Usuario\Downloads\COURS\TL\Mini_Projet 2\Donnees_Scanner-Faro\LS579_054.xyz",
    r"C:\Users\Usuario\Downloads\COURS\TL\Mini_Projet 2\Donnees_Scanner-Faro\LS579_055.xyz",
    r"C:\Users\Usuario\Downloads\COURS\TL\Mini_Projet 2\Donnees_Scanner-Faro\LS579_056.xyz",
    r"C:\Users\Usuario\Downloads\COURS\TL\Mini_Projet 2\Donnees_Scanner-Faro\LS579_057.xyz",
    r"C:\Users\Usuario\Downloads\COURS\TL\Mini_Projet 2\Donnees_Scanner-Faro\LS579_058.xyz",
    r"C:\Users\Usuario\Downloads\COURS\TL\Mini_Projet 2\Donnees_Scanner-Faro\LS579_059.xyz",
    r"C:\Users\Usuario\Downloads\COURS\TL\Mini_Projet 2\Donnees_Scanner-Faro\LS579_060.xyz"
]

# Importation des données GPS
DataGPS = np.loadtxt(GPS, skiprows=1)

# Importation des données Scanner
DataScanner = [np.loadtxt(scan_file, skiprows=0) for scan_file in scan_files]

# Définition de la fonction de rotation autour de l'axe X
def rotX(thetaX):
    theta = np.radians(thetaX)
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[1, 0, 0], 
                     [0, c, -s],
                     [0, s, c]])

# Définition de la fonction de rotation autour de l'axe Y
def rotY(thetaY):
    theta = np.radians(thetaY)
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, 0, s], 
                     [0, 1, 0],
                     [-s, 0, c]])

# Définition de la fonction de rotation autour de l'axe Z
def rotZ(thetaZ):
    theta = np.radians(thetaZ)
    c, s = np.cos(theta), np.sin(theta)
    return np.array([[c, -s, 0], 
                     [s, c, 0], 
                     [0, 0, 1]])

# Fonction de géoréférencement directe
def Georeferencement_point(GPS, Data_scan):
    # Définition des paramètres fixes
    bras_levier = np.array([0.14, 0.249, -0.076])
    rotation_sc = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])       
    # Calcul du nombre total de points
    N = sum(len(data) for data in Data_scan)
    pts_Geor = np.zeros((N, 3))   
    point_offset = 0
    profile_offset = 0      
    # Traitement de chaque fichier de scan
    for scan_data in Data_scan:
        # Tri des données par profil
        sorted_data = scan_data[scan_data[:, 1].argsort()]                
        # Extraction des identifiants de profil uniques
        profile_ids = sorted_data[:, 1].astype(int)
        unique_profiles = np.unique(profile_ids)              
        # Traitement par groupe de profils pour vectorisation
        for profile_id in unique_profiles:
            # Création du masque pour tous les points du profil
            mask = profile_ids == profile_id
            points_in_profile = sorted_data[mask, 2:5]                        
            # Calcul de l'index GPS correspondant
            gps_idx = profile_offset + profile_id + 1                      
            if gps_idx >= len(GPS):
                continue                      
            # Calcul de la matrice de rotation GPS pour ce profil
            rotation_IMU = rotZ(GPS[gps_idx, 9]) @ rotY(GPS[gps_idx, 8]) @ rotX(GPS[gps_idx, 7])
            # Transformation des coordonnées du scanner
            transformed = (rotation_sc @ points_in_profile.T).T                     
            # Ajout du bras de levier et application de la rotation GPS
            with_lever_arm = transformed + bras_levier
            georef_points = (rotation_IMU @ with_lever_arm.T).T + GPS[gps_idx, 1:4]                       
            # Stockage des résultats
            n_points = np.sum(mask)
            pts_Geor[point_offset:point_offset + n_points] = georef_points
            point_offset += n_points              
        # Mise à jour du décalage de profil pour le prochain scanner
        profile_offset += len(unique_profiles)      
    return pts_Geor[:point_offset]

# Fonction d'affichage avec Open3D
def Afficher_Open3D(points_Georef, downsample=1):
    try:
        import open3d as o3d
    except ImportError:
        print("Open3D n'est pas Installé")
        return      
    if downsample > 1:
        indices = np.arange(0, len(points_Georef), downsample)
        points_display = points_Georef[indices]
        print(f"Affichage de {len(points_display):,} Points sur {len(points_Georef):,}")
    else:
        points_display = points_Georef       
    pcd = o3d.geometry.PointCloud()
    pcd.points = o3d.utility.Vector3dVector(points_display)      
    # Calcul des couleurs basées sur l'altitude (Z)
    z_values = points_display[:, 2]
    z_normalized = (z_values - z_values.min()) / (z_values.max() - z_values.min())      
    # Création du gradient de couleurs 
    colors = np.zeros((len(points_display), 3))
    colors[:, 0] = np.clip(z_normalized * 2, 0, 1)  
    colors[:, 1] = np.clip(1 - np.abs(z_normalized * 2 - 1), 0, 1)  
    colors[:, 2] = np.clip(1 - z_normalized * 2, 0, 1)        
    pcd.colors = o3d.utility.Vector3dVector(colors)       
    # Affichage avec Open3D
    o3d.visualization.draw_geometries(
        [pcd],
        window_name="Nuage de Points Géoréférencé",
        width=1280,
        height=720,
        point_show_normal=False
    )

# Fonction d'affichage 3D avec Matplotlib 
def Afficher_figure3D(points_Georef, downsample=10):
    if len(points_Georef) > 100000:
        indices = np.arange(0, len(points_Georef), downsample)
        points_display = points_Georef[indices]
        print(f"Affichage de {len(points_display):,} Points sur {len(points_Georef):,}")
    else:
        points_display = points_Georef
    x = points_display[:, 0]
    y = points_display[:, 1]
    z = points_display[:, 2]        
    # Création de la figure 3D
    fig = plt.figure(figsize=(12, 10))
    ax = fig.add_subplot(111, projection='3d')        
    # Affichage du nuage de points avec colorisation par altitude
    scatter = ax.scatter(x, y, z, c=z, cmap='viridis', marker='.', s=1, alpha=0.6)        
    # Configuration des axes et du titre
    ax.set_xlabel('X (m)')
    ax.set_ylabel('Y (m)')
    ax.set_zlabel('Z (m)')
    ax.set_title('Nuage de Points Géoréférencé')  
    # Ajout de la barre de couleur
    plt.colorbar(scatter, ax=ax, label='Altitude (m)')
    plt.tight_layout()
    plt.show()

# Programme Principal
if __name__ == "__main__":  
    print("\nDébut du Géoréférencement")  
    PTS_Georef = Georeferencement_point(DataGPS, DataScanner)   
    print(f" Nombre de Points Traités: {len(PTS_Georef):,}")
    print(f"\nStatistiques du Nuage:")
    print(f"  X: [{PTS_Georef[:, 0].min():.2f}, {PTS_Georef[:, 0].max():.2f}]")
    print(f"  Y: [{PTS_Georef[:, 1].min():.2f}, {PTS_Georef[:, 1].max():.2f}]")
    print(f"  Z: [{PTS_Georef[:, 2].min():.2f}, {PTS_Georef[:, 2].max():.2f}]")
    print("\nChoisissez la Méthode d'Affichage:")
    print("  1. Open3D ")
    print("  2. Matplotlib ")   
    choix = input("Votre Choix (1/2): ").strip()   
    if choix == "1":
        Afficher_Open3D(PTS_Georef, downsample=1)
    else:
        Afficher_figure3D(PTS_Georef, downsample=5)