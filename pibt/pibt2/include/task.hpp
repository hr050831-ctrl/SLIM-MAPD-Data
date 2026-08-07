#pragma once
#include <graph.hpp>

static int TASK_ID_CNT = 0;

struct Task {
  int id;
  Node* loc_pickup;
  Node* loc_delivery;
  Node* loc_current;
  int timestep_appear;
  int timestep_finished;
  bool assigned;

  int agent_id;
  Node* loc_agent_when_assigned;
  int actual_steps_to_pickup;
  int actual_steps_to_delivery;
  int actual_moves_to_pickup;
  int actual_moves_to_delivery;

  static constexpr int NIL = -1;

  Task(Node* loc_p, Node* loc_d, int t)
      : id(TASK_ID_CNT++),
        loc_pickup(loc_p),
        loc_delivery(loc_d),
        loc_current(loc_p),
        timestep_appear(t),
        timestep_finished(NIL),
        assigned(false),
        agent_id(NIL),
        loc_agent_when_assigned(nullptr),
        actual_steps_to_pickup(0),
        actual_steps_to_delivery(0),
        actual_moves_to_pickup(0),
        actual_moves_to_delivery(0){};
};

using Tasks = std::vector<Task*>;
