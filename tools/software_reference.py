"""Bidirectional street costs: horizontal IDs 0–55, vertical IDs 56–111."""
import heapq
EDGES=[(r*8+c,r*8+c+1) for r in range(8) for c in range(7)]+[(i,i+8) for i in range(56)]
INDEX={tuple(sorted(e)):i for i,e in enumerate(EDGES)}
ADJ=[[] for _ in range(64)]
for i,(a,b) in enumerate(EDGES):
    ADJ[a].append((b,i)); ADJ[b].append((a,i))
for a in ADJ:a.sort()
def solve(o,d,w,parallel=False):
    if len(w)!=112 or any(not 0<=x<=15 for x in w):raise ValueError('112 weights in 0..15 required')
    dist=[100000]*64; dist[o]=0; parent=[-1]*64
    if parallel:
        for _ in range(63):
            dd=dist[:]; pp=parent[:]
            for v in range(64):
                for u,e in ADJ[v]:
                    if w[e] and dist[u]+w[e]<dd[v]:dd[v]=dist[u]+w[e];pp[v]=u
            dist,parent=dd,pp
    else:
        q=[(0,o)]
        while q:
            c,u=heapq.heappop(q)
            if c!=dist[u]:continue
            for v,e in ADJ[u]:
                if w[e] and c+w[e]<dist[v]:
                    dist[v]=c+w[e];parent[v]=u;heapq.heappush(q,(dist[v],v))
    if dist[d]==100000:return None,[]
    path=[d]
    while path[-1]!=o:path.append(parent[path[-1]])
    return dist[d],path[::-1]
def bellman_parallel(o,d,w):return solve(o,d,w,True)
def dijkstra(o,d,w):return solve(o,d,w)
def path_mask(path):return sum(1<<INDEX[tuple(sorted((a,b)))] for a,b in zip(path,path[1:]))
if __name__=='__main__':print(bellman_parallel(0,63,[1]*112))
