// JS

#include <string>
#include <fstream>
#include <iostream>
#include <filesystem>

using namespace std;
namespace fs = filesystem;

string extractFolderPath(const string& path) {
    size_t lastSlash = path.find_last_of("/\\");
    if (lastSlash != string::npos) {
        return path.substr(0, lastSlash);
    }
    return "";
}

ofstream& ofsOpen(string path){
    string folderPath = extractFolderPath(path);
    if(!folderPath.empty() && !fs::exists(folderPath)){
        try{
            fs::create_directories(folderPath);
            cout << "create folder : " << folderPath << "\n";
        }
        catch(const std::exception& e){
            cerr << "cannot create folder : " << e.what() << "\n";
            exit(-1);
        }
    }
}