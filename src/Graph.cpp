
#include "Graph.h"

#include <algorithm>
#include <stdexcept>

Graph::Graph(std::size_t nodeCount) {
  m_nodes.reserve(nodeCount);

  for (std::size_t i = 0; i < nodeCount; ++i) {
    m_nodes.emplace_back(i, 0.0, 0.0);
  }
}

std::size_t Graph::addNode(double x, double y) {
  const std::size_t id = m_nodes.size();

  m_nodes.emplace_back(id, x, y);

  return id;
}

void Graph::addEdge(std::size_t source, std::size_t destination, double cost) {
  if (!isValidNode(source))
    throw std::out_of_range("Source node does not exist.");

  if (!isValidNode(destination))
    throw std::out_of_range("Destination node does not exist.");

  m_nodes[source].addEdge(destination, cost);

  ++m_edgeCount;
}

void Graph::addUndirectedEdge(std::size_t nodeA, std::size_t nodeB,
                              double cost) {
  addEdge(nodeA, nodeB, cost);
  addEdge(nodeB, nodeA, cost);
}

const Node &Graph::getNode(std::size_t id) const {
  if (!isValidNode(id))
    throw std::out_of_range("Invalid node.");

  return m_nodes[id];
}

Node &Graph::getNode(std::size_t id) {
  if (!isValidNode(id))
    throw std::out_of_range("Invalid node.");

  return m_nodes[id];
}

const std::vector<Node> &Graph::getNodes() const { return m_nodes; }

std::size_t Graph::nodeCount() const { return m_nodes.size(); }

std::size_t Graph::edgeCount() const { return m_edgeCount; }

bool Graph::isValidNode(std::size_t id) const { return id < m_nodes.size(); }

void Graph::clearOccupancy() {
  for (Node &node : m_nodes) {
    node.clear();
  }
}
