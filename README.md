
# MOVHEX - Progetto di API - A.A. 2024/25
Progetto di Algoritmi e Strutture Dati del Politecnico di Milano nell'anno accademico 2024/2025.

### Prestazioni

<div align="center">
<table>
  <tr>
    <th>Voto </th>
    <th>Limite di Tempo [s]</th>
    <th>Limite di Memoria [MiB]</th>
  </tr>
  <tr>
    <th>18</th>
    <th>30.000 s</th>
    <th>194.0 MiB</th>
  </tr>
  <tr>
    <th>21</th>
    <th>25.250 s</th>
    <th>152.0 MiB</th>
  </tr>
  <tr>
    <th>24</th>
    <th>20.500 s</th>
    <th>110.0 MiB</th>
  </tr>
  <tr>
    <th>27</th>
    <th>12.000 s</th>
    <th>68.0 MiB</th>
  </tr>
  <tr>
    <th>30</th>
    <th>11.000 s</th>
    <th>26.0 MiB</th>
  </tr>
  <tr>
    <th>30L</th>
    <th>10.000 s</th>
    <th>26.0 MiB</th>
  </tr>
</table>

</div>

### Voto: 30L [0.999 s / 10.000 s; 6.19 MiB / 26 MiB]

<p align="center">
  <img src="docs/screenshots/eval.png">
</p>



### Strutture dati, costanti e macro

```c
// --- Constants ---
#define MAX_AIR_ROUTES 5                        // Maximum number of air routes from a single hexagon.
#define DEFAULT_COST 1                          // Default cost for a new hexagon.
#define MIN_COST 0                              // Minimum possible cost for a single hexagon.
#define MAX_COST 100                            // Maximum possible cost for a single hexagon.
#define MIN_MAX_COST_CHANGE 10                  // Maximum allowed absolute value for a single 'change_cost' command.
#define BUCKETS 33331                           // Number of buckets for cache and air routes hash maps

// --- Macros ---
#define CLAMP(V) ((V) < MIN_COST ? MIN_COST : ((V) > MAX_COST ? MAX_COST : (V)))                                        // Clamp a value within [MIN_COST, MAX_COST] range.
#define OUT_BOUNDS(COL, ROW) ((unsigned)(COL) >= (unsigned)grid_width || (unsigned)(ROW) >= (unsigned)grid_height)      // Check if coordinates are within grid bounds.
#define CACHE_NODE_KEY(SRC_IDX, DST_IDX) ((SRC_IDX << 16) | (DST_IDX))                                                  // Unique key for src-dst hexagons pair (upper 16 bits: src_idx, lower 16 bits: dst_idx).
#define HEX_IDX(COL, ROW) ((ROW) * grid_width + (COL))                                                                  // Convert 2D coordinates to a single hexagon index in the grid array.   

// --- Data Structures ---
hexagon_t *grid = NULL;                     // Hexagonal odd-r grid (array: cost(uint8_t), unreachable(bit), has_plane(bit)).
air_routes_t *air_routes = NULL;            // Air Routes hash map (array of buckets: destinations(uint32_t), count (uint8_t)).
int grid_width = 0;                         // Width of the current grid.
int grid_height = 0;                        // Height of the current grid.
int grid_hex_count = 0;                     // Total number of hexagons in the current grid (width * height).
int max_grid_hex_count = 0;                 // Maximum allocated size for the grid (to avoid unnecessary reallocations).
uint32_t *queue = NULL;                     // Dijkstra's monotonic queue (array, grid-sized).
uint32_t *dist = NULL;                      // Dijkstra's distances from source node (array, grid-sized).
cache_entry_t *cache = NULL;                // Travel cost cache hash map (array of buckets: unique_key (uint32_t), cost (uint32_t), version (uint8_t)).
uint8_t cache_version = 0;                  // Version counter for the cache (incremented on grid changes).
```

### Specifiche e note
Il progetto è stato realizzato in C, utilizzando strutture dati efficienti per gestire la griglia esagonale, le rotte aeree e la cache dei costi di viaggio. L'algoritmo di Dijkstra è stato implementato con una coda di priorità monotona per garantire prestazioni ottimali nelle operazioni di ricerca del percorso più breve.

Dalla specifica si deduce che il costo per raggiungere, da un generico esagono, i suoi 6 esagoni adiacenti (più eventuali 0-5 esagoni via aerea) è costante. Questo ha permesso l'utilizzo di una coda di priorità monotona crescente, implementata tramite array.

Nella versione più aggressiva, scelta per la valutazione, la testa di questa coda continua a spostarsi in avanti (lasciando celle vuote dietro di sé), causando un continuo aumento dell'utilizzo di memoria. Tuttavia, questo approccio permette di evitare l'uso di strutture dati più complesse, come dei veri e propri min-heap, che avrebbero introdotto un overhead temporale. I casi di test del verificatore non hanno mai causato un aumento eccessivo della memoria, permettendo di rimanere ampiamente entro i limiti richiesti.

In una versione più robusta e scalabile (30L_circular), ma leggermente più lenta (1.958 s; 7.05 MiB), questa coda monotona è stata implementata sotto forma di buffer circolare , in modo da riutilizzare i nodi precedentemente estratti ed evitare un ipotetico overflow.

In una versione standard (30L_minheap), risultata più lenta (3.473 s; 3.27 MiB), è stata implementata una coda di priorità basata su un min-heap binario , che garantisce un utilizzo della memoria più contenuto a fronte di un aumento del tempo di esecuzione. L'aumento dei tempi è dovuto all'operazione di pop della radice e al conseguente sink dell'ultimo nodo in coda spostato al suo posto, operazione che ha una complessità logaritmica.

Un'ottimizzazione significativa è derivata dal segnare alcuni esagoni come non raggiungibili a fronte di un comando di cambio di costo: queste variazioni avvengono in aree circolari, con incrementi o decrementi di un certo valore che si attenua proporzionalmente all'aumentare del raggio d'azione. Dal momento che un esagono con costo 0 non è attraversabile, gli esagoni con costo 0 interni alla zona modificata non possono essere raggiunti. Tali esagoni sono stati quindi marcati come non raggiungibili, evitando di considerarli durante l'esecuzione dell'algoritmo di Dijkstra. Casi di test più aggressivi (per esempio con cambi di costo mirati) avrebbero reso questo tentativo di ottimizzazione inefficace. Alternativamente, prima di avviare Dijkstra, si sarebbe potuto controllare che l'esagono di destinazione non fosse circondato esclusivamente da esagoni con costo 0 e che non avesse rotte aeree in entrata (sebbene in nessuno dei casi di test forniti l'esagono di arrivo fosse la destinazione di una rotta aerea).

La cache dei costi di viaggio è stata implementata tramite una tabella hash senza una complessa gestione delle collisioni: ogni nodo possiede una chiave univoca che identifica una coppia origine-destinazione di esagoni, la quale viene semplicemente sovrascritta in caso di collisione. L'implementazione si basa su un contatore di versione: ogni volta che la griglia viene modificata (ad esempio tramite init, change_cost o toggle_air_route), il contatore viene incrementato. Questo meccanismo invalida automaticamente tutte le voci della cache senza la necessità di rimuoverle esplicitamente, semplificandone notevolmente la gestione.
