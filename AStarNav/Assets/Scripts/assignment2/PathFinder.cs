using UnityEngine;
using System.Collections.Generic;


public class PathFinder : MonoBehaviour
{
   public static (List<Vector3>, int) AStar(GraphNode start, GraphNode destination, Vector3 target)
   { // A* pathfinding algorithm
   // Returns a list of Vector3 positions and the number of nodes expanded
       // List representing the "frontier" or open set - nodes to be evaluated
       var frontier = new List<(GraphNode node, GraphNode from, Wall wallFrom, float g, float h)>(); 
       // Set to keep track of visited nodes
       var visited = new HashSet<int>();
       // Dictionary to keep track of g scores (cost from start to node)
       var gScore = new Dictionary<int, float>();
       // Dictionary to keep track of the best path to each node
       var cameFrom = new Dictionary<int, (GraphNode from, Wall wallFrom)>();

        // Initialize the starting node
        // Calculate the heuristic (h) for the starting node; straight-line distance to target
       float startH = Vector3.Distance(start.GetCenter(), target);
       // Add the starting node to the frontier with no previous node or wall
       frontier.Add((start, null, null, 0f, startH));
       // Initialize the g score for the starting node to 0
       gScore[start.GetID()] = 0f;


       int nodesExpanded = 0; // count of nodes expanded


       while (frontier.Count > 0) // Main A* loop - continues while there are nodes to explore
       {
           // Sort the frontier by f = g + h (total cost)
           frontier.Sort((a, b) => (a.g + a.h).CompareTo(b.g + b.h));
           // Get the node with the lowest f score
           var current = frontier[0];
           // Remove it from the frontier
           frontier.RemoveAt(0);


           if (current.node == destination) // If we have reached the destination node, reconstruct and return the path
           {
               var path = new List<Vector3> { target }; // Start path with clicked target position
               GraphNode n = current.node; // Start backtracking from the destination node


                // Backtrack through the cameFrom dictionary to reconstruct the path
               while (cameFrom.ContainsKey(n.GetID()))
               {
                    // Get the previous node and wall from the cameFrom dictionary
                   var entry = cameFrom[n.GetID()];
                   // Add the wall's midpoint to the beginning path
                   path.Insert(0, entry.wallFrom.midpoint); // Insert at the beginning
                   n = entry.from; // Move to the previous node
               }


               return (path, nodesExpanded); // Return the reconstructed path and the number of nodes expanded
           }


           if (visited.Contains(current.node.GetID())) // If the node has already been visited, skip it
               continue;


           visited.Add(current.node.GetID()); // Mark the node as visited
           nodesExpanded++; // Count this node as expanded


           foreach (GraphNeighbor neighbor in current.node.GetNeighbors()) // Loop through all the neighbors of the current node
           {
               GraphNode next = neighbor.GetNode(); // Get the neighbor node
               Wall wall = neighbor.GetWall(); // Get the wall between current and neighbor

                // Tentative cost to reach the neighbor node
               float tentativeG = gScore[current.node.GetID()] + Vector3.Distance(current.node.GetCenter(), next.GetCenter());

                // If the neighbor node has not been visited or the tentative cost is lower than the current g score
               if (!gScore.ContainsKey(next.GetID()) || tentativeG < gScore[next.GetID()])
               {
                   gScore[next.GetID()] = tentativeG; // Record the best cost to reach this node
                   float h = Vector3.Distance(next.GetCenter(), target); // Calculate the heuristic for the neighbor node
                   frontier.Add((next, current.node, wall, tentativeG, h)); // Add the neighbor to the frontier
                   cameFrom[next.GetID()] = (current.node, wall); // Record the path to this neighbor node
               }
           }
       }


       return (new List<Vector3>(), nodesExpanded); // If no path is found, return an empty list and the number of nodes expanded
   }


   public Graph graph; // Reference to the graph object used for pathfinding


   void Start() // start is called once before the first execution of Update aftert the Monobehavior is created
   {
       EventBus.OnTarget += PathFind; // 
       EventBus.OnSetGraph += SetGraph;
   }


   void Update() { } // update is called once per frame


   public void SetGraph(Graph g)
   {
       graph = g;
   }


   public void PathFind(Vector3 target) // entry point 
   {
       if (graph == null) return;

        // find start and destination nodes in graph
       GraphNode start = null;
       GraphNode destination = null;


       foreach (var n in graph.all_nodes)
       {
           if (Util.PointInPolygon(transform.position, n.GetPolygon()))
               start = n;
           if (Util.PointInPolygon(target, n.GetPolygon()))
               destination = n;
       }


       if (destination != null)
       {
            // only find path is destination is inside path
           EventBus.ShowTarget(target);
           (List<Vector3> path, int expanded) = PathFinder.AStar(start, destination, target);
           Debug.Log("found path of length " + path.Count + " expanded " + expanded + " nodes, out of: " + graph.all_nodes.Count);
           EventBus.SetPath(path);
       }
   }
}

