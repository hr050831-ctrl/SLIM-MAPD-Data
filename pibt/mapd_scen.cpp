/**
 * @file mapd_scen.cpp
 * @brief MAPD with MovingAI scenario file support
 *
 * Loads MAPD tasks from MovingAI scenario files (pickup=start, delivery=goal).
 *
 * Usage:
 *   ./mapd_scen -m <map_file> -c <scen_file> -a <agents> -t <tasks> -s PIBT -o result.txt -v
 *
 * Example:
 *   ./mapd_scen -m warehouse.map -c warehouse.scen -a 50 -t 500 -s PIBT -o result.txt -v
 */

#include <getopt.h>

#include <default_params.hpp>
#include <iostream>
#include <pibt_mapd.hpp>
#include <problem.hpp>
#include <tp.hpp>

void printHelp();
std::unique_ptr<MAPD_Solver> getSolver(const std::string solver_name,
                                       MAPD_Instance* P, bool verbose, int argc,
                                       char* argv[], bool use_distance_table);

int main(int argc, char* argv[])
{
  std::string map_file = "";
  std::string scen_file = "";
  std::string output_file = DEFAULT_OUTPUT_FILE;
  std::string solver_name = "PIBT";
  bool verbose = false;
  bool log_short = false;
  bool use_distance_table = false;

  int num_agents = 50;
  int num_tasks = 500;
  float task_frequency = 1.0f;
  int max_comp_time = 1800000;
  int max_timestep = 10000;
  int seed = 0;

  char* argv_copy[argc + 1];
  for (int i = 0; i < argc; ++i) argv_copy[i] = argv[i];

  struct option longopts[] = {
      {"map", required_argument, 0, 'm'},
      {"scen", required_argument, 0, 'c'},
      {"agents", required_argument, 0, 'a'},
      {"tasks", required_argument, 0, 't'},
      {"frequency", required_argument, 0, 'f'},
      {"output", required_argument, 0, 'o'},
      {"solver", required_argument, 0, 's'},
      {"verbose", no_argument, 0, 'v'},
      {"help", no_argument, 0, 'h'},
      {"time-limit", required_argument, 0, 'T'},
      {"max-timestep", required_argument, 0, 'M'},
      {"seed", required_argument, 0, 'S'},
      {"log-short", no_argument, 0, 'L'},
      {"use-distance-table", no_argument, 0, 'd'},
      {0, 0, 0, 0},
  };

  int opt, longindex;
  opterr = 0;
  while ((opt = getopt_long(argc, argv, "m:c:a:t:f:o:s:vhT:M:S:Ld", longopts,
                            &longindex)) != -1) {
    switch (opt) {
      case 'm':
        map_file = std::string(optarg);
        break;
      case 'c':
        scen_file = std::string(optarg);
        break;
      case 'a':
        num_agents = std::atoi(optarg);
        break;
      case 't':
        num_tasks = std::atoi(optarg);
        break;
      case 'f':
        task_frequency = std::atof(optarg);
        break;
      case 'o':
        output_file = std::string(optarg);
        break;
      case 's':
        solver_name = std::string(optarg);
        break;
      case 'v':
        verbose = true;
        break;
      case 'h':
        printHelp();
        return 0;
      case 'L':
        log_short = true;
        break;
      case 'T':
        max_comp_time = std::atoi(optarg);
        break;
      case 'M':
        max_timestep = std::atoi(optarg);
        break;
      case 'S':
        seed = std::atoi(optarg);
        break;
      case 'd':
        use_distance_table = true;
        break;
      default:
        break;
    }
  }

  // Validate required arguments.
  if (map_file.empty() || scen_file.empty()) {
    std::cerr << "Error: Must specify --map and --scen files\n" << std::endl;
    printHelp();
    return 1;
  }

  std::cout << "========== MAPD with Scenario File ==========" << std::endl;
  std::cout << "Map file: " << map_file << std::endl;
  std::cout << "Scen file: " << scen_file << std::endl;
  std::cout << "Agents: " << num_agents << std::endl;
  std::cout << "Tasks: " << num_tasks << std::endl;
  std::cout << "Task frequency: " << task_frequency << std::endl;
  std::cout << "Solver: " << solver_name << std::endl;
  std::cout << "==============================================" << std::endl;

  // Create the scenario-backed MAPD instance.
  auto P = new MAPD_Instance(
      map_file, scen_file, num_agents, num_tasks,
      task_frequency, seed, max_timestep, max_comp_time
  );

  // Construct and run the selected solver.
  auto solver = getSolver(solver_name, P, verbose, argc, argv_copy, use_distance_table);
  solver->setLogShort(log_short);
  solver->solve();

  if (solver->succeed() && !solver->getSolution().validate(P)) {
    std::cout << "error@mapd_scen: invalid results" << std::endl;
    delete P;
    return 1;
  }

  solver->printResult();

  // Write the result log.
  solver->makeLog(output_file);
  if (verbose) {
    std::cout << "save result as " << output_file << std::endl;
  }

  delete P;
  return 0;
}

std::unique_ptr<MAPD_Solver> getSolver(const std::string solver_name,
                                       MAPD_Instance* P, bool verbose, int argc,
                                       char* argv[], bool use_distance_table)
{
  std::unique_ptr<MAPD_Solver> solver;
  if (solver_name == "PIBT") {
    solver = std::make_unique<PIBT_MAPD>(P, use_distance_table);
  } else if (solver_name == "TP") {
    solver = std::make_unique<TP>(P, use_distance_table);
  } else {
    std::cout << "warn@mapd_scen: "
              << "unknown solver name, " + solver_name + ", continue by PIBT"
              << std::endl;
    solver = std::make_unique<PIBT_MAPD>(P, use_distance_table);
  }
  solver->setParams(argc, argv);
  solver->setVerbose(verbose);
  return solver;
}

void printHelp()
{
  std::cout
      << "\nUsage: ./mapd_scen [OPTIONS]\n"
      << "\n**Supports MovingAI scenario files for MAPD**\n\n"
      << "  -m --map [FILE_PATH]          map file path (required)\n"
      << "  -c --scen [FILE_PATH]         scenario file path (required)\n"
      << "  -a --agents [INT]             number of agents (default: 50)\n"
      << "  -t --tasks [INT]              number of tasks (default: 500)\n"
      << "  -f --frequency [FLOAT]        task arrival frequency (default: 1.0)\n"
      << "  -o --output [FILE_PATH]       output file path\n"
      << "  -v --verbose                  print additional info\n"
      << "  -h --help                     help\n"
      << "  -d --use-distance-table       use pre-computed distance table\n"
      << "  -s --solver [SOLVER_NAME]     solver: PIBT, TP (default: PIBT)\n"
      << "  -T --time-limit [INT]         max computation time (ms)\n"
      << "  -M --max-timestep [INT]       max simulation timestep\n"
      << "  -S --seed [INT]               random seed (default: 0)\n"
      << "  -L --log-short                use short log\n"
      << "\nExample:\n"
      << "  ./mapd_scen -m warehouse.map -c warehouse.scen -a 50 -t 500 -s PIBT -v\n"
      << std::endl;
  // each solver
  PIBT_MAPD::printHelp();
  TP::printHelp();
}
