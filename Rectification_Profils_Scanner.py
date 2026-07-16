import pandas as pd

df = pd.read_csv(
    "LS579_060.xyz",
    sep=r"\s+",   
    header=None,
    engine="python"
)
df.columns = ["Ligne", "Profil", "X", "Y", "Z", "R", "V", "B"]
df = df.apply(pd.to_numeric, errors='coerce')
df_sorted = df.sort_values(by=["Profil", "Ligne"]).reset_index(drop=True)
df_sorted.to_csv("LS579_060.xyz", sep=" ", index=False, header=False)
print("Fichier ordonné : LS579_060.xyz")
