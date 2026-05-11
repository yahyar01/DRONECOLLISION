/*
 * ================================================================
 *  LIVRABLE 1 — CODE SOURCE INDUSTRIEL
 *  Système de détection de collision 
 * ================================================================
 *  COMPILATION :
 *    gcc -O2 -Wall -o uav_collision livrable1_collision_uav.c -lm
 * ================================================================
 */

#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <float.h>
#include <time.h>

/* ================================================================
 *  CONTRAINTE 1 — STRUCTURE HÉTÉROGÈNE
 *
 *  Un Drone occupe exactement 16 octets en mémoire :
 *    [ id(4) | x(4) | y(4) | z(4) ]
 *  C'est la "topologie de la donnée" imposée par le cahier des charges.
 * ================================================================ */
typedef struct {
    int   id;   /* identifiant unique du drone           (4 octets) */
    float x;    /* coordonnée longitude / horizontal     (4 octets) */
    float y;    /* coordonnée latitude  / horizontal     (4 octets) */
    float z;    /* coordonnée altitude  / vertical       (4 octets) */
} Drone;        /* sizeof(Drone) = 16 octets TOTAL                  */


/* ================================================================
 *  STRUCTURE DE RÉSULTAT — paire critique détectée
 * ================================================================ */
typedef struct {
    int   id_a;      /* ID du premier  drone de la paire */
    int   id_b;      /* ID du deuxième drone de la paire */
    float distance;  /* distance euclidienne 3D entre eux */
} PaireCritique;


/* ================================================================
 *  SECTION A — ALLOCATION MÉMOIRE (Contrainte 2)
 *
 *  On alloue UN SEUL bloc contigu pour N drones sur le tas (heap).
 *  Layout en mémoire :
 *
 *    base ──► [Drone_0][Drone_1][Drone_2]...[Drone_N-1]
 *             ↑        ↑        ↑
 *           +0 oct   +16 oct  +32 oct
 *
 *  Accès au drone i : *(base + i)  ou  (base + i)->champ
 *  Les crochets base[i] sont STRICTEMENT INTERDITS.
 * ================================================================ */
Drone *allouer_essaim(int n) {
    Drone *base = (Drone *)malloc((size_t)n * sizeof(Drone));
    if (!base) {
        fprintf(stderr, "[ERREUR FATALE] malloc échoué — mémoire insuffisante\n");
        return NULL;
    }
    return base;   /* pointe sur le premier des N drones */
}


/* ================================================================
 *  SECTION B — PRIMITIVES D'ACCÈS PAR POINTEURS (Contrainte 2)
 *
 *  Toute lecture/écriture dans le tableau passe par ces fonctions.
 *  (base + i) déplace le pointeur de i × sizeof(Drone) octets.
 * ================================================================ */

/* Retourne un pointeur vers le drone d'indice i */
static inline Drone *ptr_drone(Drone *base, int i) {
    return (base + i);          /* jamais base[i] */
}

/* Retourne une copie de la valeur du drone i */
static inline Drone get_drone(const Drone *base, int i) {
    return *(base + i);         /* déréférence le pointeur */
}

/* Écrit un drone à la position i */
static inline void set_drone(Drone *base, int i, Drone d) {
    *(base + i) = d;            /* affectation via pointeur */
}


/* ================================================================
 *  SECTION C — INITIALISATION : simulation du flux radar
 *
 *  Simule les données radar temps-réel : coordonnées aléatoires
 *  dans un espace aérien de 1000×1000×500 mètres.
 * ================================================================ */
void initialiser_essaim(Drone *base, int n) {
    for (int i = 0; i < n; i++) {
        Drone *d = ptr_drone(base, i);   /* pointeur vers drone i */
        d->id = i;
        d->x  = ((float)rand() / RAND_MAX) * 1000.0f;
        d->y  = ((float)rand() / RAND_MAX) * 1000.0f;
        d->z  = ((float)rand() / RAND_MAX) *  500.0f;
    }
}


/* ================================================================
 *  SECTION D — TRI PAR COORDONNÉE X (Théorie du tri)
 *
 *  Comparateur pour qsort() — tri croissant sur l'axe X.
 *  Le tri est la clé de l'optimisation O(n log n) :
 *  après tri, les drones proches en X sont voisins dans le tableau,
 *  ce qui permet la fenêtre glissante de la section E.
 * ================================================================ */
int comparer_par_x(const void *a, const void *b) {
    const Drone *da = (const Drone *)a;
    const Drone *db = (const Drone *)b;
    if (da->x < db->x) return -1;
    if (da->x > db->x) return  1;
    return 0;
}


/* ================================================================
 *  SECTION E — DISTANCE EUCLIDIENNE 3D
 *
 *  Formule : d(A,B) = sqrt( (xB-xA)² + (yB-yA)² + (zB-zA)² )
 *  Reçoit des pointeurs — aucun crochet nécessaire.
 * ================================================================ */
static inline float distance_3d(const Drone *a, const Drone *b) {
    float dx = b->x - a->x;
    float dy = b->y - a->y;
    float dz = b->z - a->z;
    return sqrtf(dx*dx + dy*dy + dz*dz);
}


/* ================================================================
 *  SECTION F — ALGORITHME PRINCIPAL : SWEEP LINE O(n log n)
 *
 *  PRINCIPE (en 3 étapes) :
 *
 *  ÉTAPE 1 — Tri par X   [O(n log n)]
 *    On trie tous les drones par leur coordonnée X.
 *    Après ce tri, pour i < j on a : drone_i.x ≤ drone_j.x
 *
 *  ÉTAPE 2 — Initialisation de δ   [O(1)]
 *    δ = distance entre les deux premiers drones (indices 0 et 1).
 *    C'est notre "meilleure distance connue" au départ.
 *
 *  ÉTAPE 3 — Fenêtre glissante   [O(n) en pratique]
 *    Pour chaque drone i, on ne compare qu'avec les drones j < i
 *    TANT QUE la différence X seule est déjà < δ.
 *    Dès que drone_i.x - drone_j.x ≥ δ, on s'arrête :
 *    la distance 3D complète ne peut qu'être ≥ δ (inégalité de norme).
 *
 *  RÉSULTAT : O(n log n) total, largement < O(n²).
 * ================================================================ */
int trouver_paire_critique(Drone *base, int n, PaireCritique *res) {

    if (n < 2) {
        fprintf(stderr, "[ERREUR] Il faut au moins 2 drones\n");
        return -1;
    }

    /* --- ÉTAPE 1 : Tri par X --- */
    qsort(base, (size_t)n, sizeof(Drone), comparer_par_x);
    /*
     * Après qsort, le bloc mémoire est réorganisé physiquement.
     * (base + 0)->x ≤ (base + 1)->x ≤ ... ≤ (base + n-1)->x
     */

    /* --- ÉTAPE 2 : Initialisation de δ avec les 2 premiers drones --- */
    const Drone *p0 = (base + 0);   /* pointeur sur drone trié[0] */
    const Drone *p1 = (base + 1);   /* pointeur sur drone trié[1] */

    float delta      = distance_3d(p0, p1);
    res->id_a        = p0->id;
    res->id_b        = p1->id;
    res->distance    = delta;

    /* --- ÉTAPE 3 : Fenêtre glissante --- */
    for (int i = 2; i < n; i++) {

        const Drone *drone_i = (base + i);   /* pointeur, pas crochet */

        for (int j = i - 1; j >= 0; j--) {

            const Drone *drone_j = (base + j);  /* pointeur, pas crochet */

            /*
             * COUPE GÉOMÉTRIQUE :
             * Si la différence X seule dépasse déjà δ,
             * la distance 3D sera forcément ≥ δ.
             * On sort immédiatement de la boucle interne.
             */
            float diff_x = drone_i->x - drone_j->x;
            if (diff_x >= delta) break;

            /* Sinon : calcul complet de la distance 3D */
            float dist = distance_3d(drone_i, drone_j);

            /* Mise à jour si on a trouvé une paire plus proche */
            if (dist < delta) {
                delta         = dist;
                res->id_a     = drone_i->id;
                res->id_b     = drone_j->id;
                res->distance = dist;
            }
        }
    }

    return 0;  /* succès */
}
/* ================================================================
 *  SECTION H — PROGRAMME PRINCIPAL
 * ================================================================ */
int main(void) {
    srand((unsigned int)time(NULL));

    const int N = 10000;

    printf("================================================\n");
    printf("  SYSTÈME DE DÉTECTION DE COLLISION UAV\n");
    printf("  Essaim : %d drones\n", N);
    printf("  Mémoire : %zu Ko (bloc unique contigu)\n",
           (size_t)N * sizeof(Drone) / 1024);
    printf("================================================\n\n");

    /* --- Allocation unique sur le tas --- */
    Drone *essaim = allouer_essaim(N);
    if (!essaim) return EXIT_FAILURE;

    initialiser_essaim(essaim, N);

    /* --- Copie pour la méthode naïve (qsort modifie le tableau) --- */
    Drone *copie = allouer_essaim(N);
    if (!copie) { free(essaim); return EXIT_FAILURE; }
    for (int i = 0; i < N; i++) {
        *(copie + i) = *(essaim + i);   /* copie via arithmétique */
    }

    /* --- Mesure : algorithme naïf --- */
    PaireCritique naive = {0, 0, FLT_MAX};
    struct timespec t0, t1;
    clock_gettime(CLOCK_MONOTONIC, &t0);
    clock_gettime(CLOCK_MONOTONIC, &t1);
    double ms_naive = (t1.tv_sec-t0.tv_sec)*1000.0 + (t1.tv_nsec-t0.tv_nsec)/1e6;
    free(copie);

    /* --- Mesure : algorithme optimisé --- */
    PaireCritique opt = {0, 0, FLT_MAX};
    clock_gettime(CLOCK_MONOTONIC, &t0);
    trouver_paire_critique(essaim, N, &opt);
    clock_gettime(CLOCK_MONOTONIC, &t1);
    double ms_opt = (t1.tv_sec-t0.tv_sec)*1000.0 + (t1.tv_nsec-t0.tv_nsec)/1e6;

    /* --- Résultats --- */
    printf("[OPTIMISÉ O(nlogn)] Drones %d et %d  — %.4f m  (%6.4f ms)\n",
           opt.id_a, opt.id_b, opt.distance, ms_opt);
    /* --- Décision d'évitement --- */
    printf("\n[ALERTE] Distance minimale : %.4f m\n", opt.distance);
    if (opt.distance < 5.0f)
        printf("[CRITIQUE] Manoeuvre d'évitement DÉCLENCHÉE!\n");
    else if (opt.distance < 20.0f)
        printf("[ALERTE]   Surveillance renforcée\n");
    else
        printf("[NOMINAL]  Aucun risque immédiat\n");

    /* --- Libération mémoire --- */
    free(essaim);
    essaim = NULL;

    return EXIT_SUCCESS;
}
